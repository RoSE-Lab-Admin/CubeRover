#!/usr/bin/env python3
"""Drive a list of dynamics-exploration commands on the real rover, one at a time, with exactly
the safety rules of waypoint_mode gp_dyn / dyn (nav2_stack/dynamics_explorer.py), and record
everything for analyze_dyn_test.py.

Per command:
  1. stop (zero until the applied command, cmd_vel_out, has settled)
  2. predict its path from the current pose: kinematics, kinematics at --wide-yaw-gain x the yaw
     rate, straight (no turning), and (with --model) a plain from-scratch MLP; it may only be
     driven if every predicted
     footprint keeps >= --min-clearance (0.5 m) from the costmap's LETHAL cells. If the next
     command is not allowed here, the first allowed one later in the list goes first; if none is
     allowed, you are asked to move the rover (joystick) to open space.
  3. you confirm (Enter = drive, s = skip, q = quit; --auto: no questions)
  4. drive it open loop on /cmd_vel for --hold s; cancelled (zero) when the measured clearance
     drops below --abort-clearance (0.4 m) or the pose goes stale; Ctrl-C stops the rover too.
Commands slower than --min-vx (0.08 m/s, MPPI's deadband) or tighter than --min-radius
(commanded |vx|/|wz|, 0.3 m; 0.2 m for the boost preset), as in the trial modes, are refused, as
are commands beyond the base controller's 0.3 m/s / 1.0 rad/s.

Output in --out DIR: bag/ (ros2 bag record of the trial topics), commands.csv (one row per
command: times, poses, outcome, predicted / measured clearance), predictions.pkl (the predicted
paths). Then:  python3 scripts/dyn_test/analyze_dyn_test.py DIR

Needs (see scripts/dyn_test/README.md): rover Pi hardware_startup, OptiTrack, and
`ros2 launch nav2_stack nav2.launch.py` (rover_pose -> /rover/pose, global costmap). Run from a
terminal (it asks questions), workspace sourced:
    source ~/cuda_end/bin/activate && source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 scripts/dyn_test/dyn_command_test.py --out ~/AL_scripts/dyn_test_$(date +%m_%d_%H%M)
"""
import argparse
import csv
import math
import pickle
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from nav2_stack import dynamics_explorer as dx
from nav2_stack.escape import Escaper, LETHAL, default_planner_id

# default list, gentle to tight per speed, forward then reverse (all on the trial modes' grid,
# none tighter than 0.3 m commanded: 0.2/0.63 = 0.32 m is MPPI's full lock at full speed)
PRESETS = {
    "tight": [(0.20, 0.36), (0.20, -0.36), (0.20, 0.54), (0.20, -0.54), (0.20, 0.63), (0.20, -0.63),
              (0.15, 0.45), (0.15, -0.45), (0.10, 0.27), (0.10, -0.27),
              (-0.20, 0.63), (-0.20, -0.63), (-0.15, 0.45), (-0.15, -0.45),
              (-0.10, 0.27), (-0.10, -0.27)],
    "short": [(0.20, 0.36), (0.20, 0.63), (0.20, -0.63), (0.10, 0.27), (-0.20, 0.63), (-0.10, -0.27)],
    # 12/09: how tight can it turn faster / with more yaw rate (joystick turbo: 0.35 m/s, 1.0 rad/s;
    # the base controller caps 0.3 m/s, 1.0 rad/s). Beyond MPPI's 0.2 / 0.63; per speed gentle to
    # tight, both directions, then reverse at 0.3. Tightest 0.2 m commanded (0.2 / 1.0): the inner
    # wheels still roll forward (half track 0.17 m), so no turn on the spot. Use with --hold auto.
    "boost": [(v, s * w) for v in (0.20, 0.25, 0.30) for w in (0.63, 0.80, 1.00) for s in (1, -1)]
             + [(-0.30, 0.63), (-0.30, -0.63), (-0.30, 1.00), (-0.30, -1.00)],
    # 12/09: the same turns with a faster angular ramp on the Pi (angular.z.max_acceleration),
    # within the motor limit vx + 0.17 |wz| <= ~0.43 m/s (faster outer wheels faulted, 12/09)
    "ramp": [(0.20, 0.63), (0.20, -0.63), (0.20, 0.80), (0.20, -0.80), (0.20, 1.00), (0.20, -1.00),
             (0.25, 0.80), (0.25, -0.80), (-0.20, 0.80), (-0.20, -0.80)],
}
# the Pi's base controller limits (roseybot_controllers.yaml, live 12/09): faster is clipped there
CTRL_MAX_VX, CTRL_MAX_WZ = 0.30, 1.00
# preset-specific default for --min-radius (else the trial modes' dx.MIN_CMD_RADIUS)
PRESET_MIN_RADIUS = {"boost": 0.2, "ramp": 0.2}
BASE_CONTROLLER = "/roseybot_base_controller"
ROLLOUT_NAMES = ["kinematics", "wide_turn", "straight", "nn"]
CSV_FIELDS = ["idx", "vx", "wz", "r_cmd", "outcome", "t_start", "t_end", "held_s",
              "x0", "y0", "yaw0", "x1", "y1", "yaw1", "min_clearance",
              "pred_clr_kinematics", "pred_clr_wide_turn", "pred_clr_straight", "pred_clr_nn"]


class TestNode(Node):
    """Pose for the explorer: pose(), pose_stamp, safety_stop (as autonomous_trials' PoseWatcher)."""

    def __init__(self, topic):
        super().__init__("dyn_command_test")
        self.xy = self.yaw = None
        self.pose_stamp = 0.0
        self.att = None          # (pitch, roll): step 0 of a terrain model's rollout
        self.safety_stop = False
        self.create_subscription(PoseStamped, topic, self._cb, 10)

    def _cb(self, m):
        q = m.pose.orientation
        self.xy = (m.pose.position.x, m.pose.position.y)
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose_stamp = time.monotonic()
        self.att = (math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))),
                    math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))

    def pose(self):
        return None if self.xy is None else (self.xy[0], self.xy[1], self.yaw)


def fresh_pose(node, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
        if node.pose() is not None and time.monotonic() - node.pose_stamp < 0.2:
            return node.pose()
    return None


def map_costmap(esc):
    """Fallback without Nav2: the installed map.pgm (the global costmap's static layer)."""
    import yaml
    from ament_index_python.packages import get_package_share_directory
    share = Path(get_package_share_directory("nav2_stack")) / "maps"
    meta = yaml.safe_load(open(share / "map.yaml"))
    with open(share / meta["image"], "rb") as f:
        f.readline()
        line = f.readline()
        while line.startswith(b"#"):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(), np.uint8).reshape(h, w)[::-1]
    occ = (255 - img) / 255.0 > meta["occupied_thresh"]
    esc.res = float(meta["resolution"])
    esc.ox, esc.oy = float(meta["origin"][0]), float(meta["origin"][1])
    esc._build(np.where(occ, LETHAL, 0).astype(np.uint8))


def read_ramp_az(node, timeout=5.0):
    """The base controller's angular.z.max_acceleration (rad/s^2), or 0.4 (since 12/09) with a
    warning. Note: a value set at runtime may not be in effect until the controller is reconfigured
    -- the analysis checks the real ramp in cmd_vel_out."""
    from rcl_interfaces.srv import GetParameters
    cli = node.create_client(GetParameters, f"{BASE_CONTROLLER}/get_parameters")
    if cli.wait_for_service(timeout_sec=timeout):
        fut = cli.call_async(GetParameters.Request(names=["angular.z.max_acceleration"]))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        if fut.done() and fut.result() is not None and fut.result().values:
            v = fut.result().values[0].double_value
            if v > 0:
                return float(v)
    print(f"WARNING: could not read {BASE_CONTROLLER} angular.z.max_acceleration -- assuming 0.4 "
          f"(pass --ramp-az if it was changed)")
    return 0.4


def parse_commands(s):
    if s in PRESETS:
        return list(PRESETS[s])
    return [tuple(float(v) for v in c.split(",")) for c in s.split(";") if c.strip()]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--commands", default="tight",
                    help=f"preset ({', '.join(PRESETS)}) or 'vx,wz;vx,wz;...'. Default: tight")
    ap.add_argument("--hold", default=str(dx.HOLD_S),
                    help="s each command is held (default 5), or 'auto': the rate limiter's ramp to "
                         "the command (|wz| / 0.4 rad/s^2: 2.5 s for 1.0 rad/s) + --steady s")
    ap.add_argument("--ramp-az", type=float, default=None,
                    help="rad/s^2 the base controller ramps the yaw rate at (predicted paths, --hold "
                         "auto). Default: read angular.z.max_acceleration from the base controller "
                         "(0.4 if that fails). The analysis checks the real ramp in cmd_vel_out")
    ap.add_argument("--steady", type=float, default=3.0,
                    help="--hold auto: s held after the ramp (steady turning to measure). Default 3")
    ap.add_argument("--min-vx", type=float, default=dx.MIN_VX,
                    help="slowest |vx| (m/s) allowed (0.08 = MPPI's VelocityDeadbandCritic)")
    ap.add_argument("--min-radius", type=float, default=None,
                    help="tightest commanded |vx|/|wz| (m) allowed (0.3)")
    ap.add_argument("--min-clearance", type=float, default=dx.MIN_CLEARANCE)
    ap.add_argument("--abort-clearance", type=float, default=dx.ABORT_CLEARANCE)
    ap.add_argument("--wide-yaw-gain", type=float, default=dx.WIDE_YAW_GAIN)
    ap.add_argument("--model", type=Path, default=None,
                    help="from-scratch model (.pt: plain MLP, terrain MLP or slip GP) that must "
                         "also agree (optional)")
    ap.add_argument("--pose-topic", default="/rover/pose")
    ap.add_argument("--auto", action="store_true", help="no confirmation before each command")
    ap.add_argument("--no-bag", action="store_true")
    args = ap.parse_args()

    if args.min_clearance < dx.MIN_CLEARANCE or args.abort_clearance < dx.ABORT_CLEARANCE:
        print(f"WARNING: clearances below the trial modes' ({dx.MIN_CLEARANCE} / {dx.ABORT_CLEARANCE} m)")
    dx.MIN_CLEARANCE, dx.ABORT_CLEARANCE, dx.WIDE_YAW_GAIN = (
        args.min_clearance, args.abort_clearance, args.wide_yaw_gain)
    cmds = parse_commands(args.commands)
    if args.min_radius is None:
        args.min_radius = PRESET_MIN_RADIUS.get(args.commands, dx.MIN_CMD_RADIUS)
    over = [c for c in cmds if abs(c[0]) > CTRL_MAX_VX + 1e-9 or abs(c[1]) > CTRL_MAX_WZ + 1e-9]
    if over:
        sys.exit(f"refused (beyond the base controller's {CTRL_MAX_VX} m/s / {CTRL_MAX_WZ} rad/s, it "
                 f"would clip them): {over}")
    bad = [c for c in cmds if abs(c[0]) < args.min_vx - 1e-9 or abs(c[0]) < args.min_radius * abs(c[1]) - 1e-9]
    if bad:
        sys.exit(f"refused (slower than {args.min_vx} m/s or tighter than {args.min_radius} m "
                 f"commanded): {bad}")
    args.out.mkdir(parents=True, exist_ok=True)

    from nav2_stack.autonomous_trials import BAG_TOPICS, parse_nav2_param_yaml
    from ament_index_python.packages import get_package_share_directory
    parsed = parse_nav2_param_yaml((Path(get_package_share_directory("nav2_stack")) / "config"
                                    / "nav2_param2.yaml").read_text())

    rclpy.init()
    node = TestNode(args.pose_topic)
    ramp_az = args.ramp_az if args.ramp_az is not None else read_ramp_az(node)
    # every predicted profile (dynamics_explorer.applied_profile) and the settle use this ramp
    import nav2_stack.escape as escmod
    dx.RAMP_AZ = escmod.RAMP_AZ = ramp_az
    print(f"angular ramp {ramp_az:.3f} rad/s^2 ({'--ramp-az' if args.ramp_az is not None else 'base controller'}): "
          f"{1.0 / ramp_az:.1f} s to 1.0 rad/s")
    if args.hold == "auto":
        holds = [max(abs(v) / dx.RAMP_AX, abs(w) / dx.RAMP_AZ) + args.steady for v, w in cmds]
    else:
        holds = [float(args.hold)] * len(cmds)
    esc = Escaper(node, node.pose, default_planner_id())
    pose = fresh_pose(node)
    if pose is None:
        sys.exit(f"no pose on {args.pose_topic} -- is nav2.launch.py (rover_pose) and OptiTrack running?")

    def costmap_ok():
        # a costmap fetched before Nav2 has loaded the map is empty / tiny: the rover is off it
        return (esc.grid is not None and (esc.grid == LETHAL).any()
                and esc._clearance(pose) > 0.0)
    t_end = time.monotonic() + 60.0
    while True:
        esc.grid = None
        if esc._load_costmap(timeout=5.0) and costmap_ok():
            print("costmap: /global_costmap/get_costmap")
            break
        if time.monotonic() > t_end:
            print("costmap: no valid global costmap from Nav2 within 60 s -- using the installed map.pgm")
            map_costmap(esc)
            break
        print("waiting for Nav2's global costmap (map not loaded yet) ...")
        time.sleep(3.0)
    if not costmap_ok():
        sys.exit("the rover is in or off the map's obstacles (clearance 0) -- drive it into the open first")
    esc._load_costmap = lambda *a, **k: True
    X = dx.DynamicsExplorer(node, esc, args.out, parsed["fmean"], parsed["fstd"], select="random",
                            hold_s=max(holds), history=parsed["nn_history_steps"], min_radius=0.0, min_vx=0.0,
                            log=print)
    X.cands = [(float(v), float(w)) for v, w in cmds]
    X.profiles = [dx.applied_profile(v, w, h) for (v, w), h in zip(X.cands, holds)]
    if args.model is not None:
        X.set_model(args.model)
    names = ROLLOUT_NAMES[:3] + (["nn"] if X.nn is not None else [])
    print(f"{len(cmds)} commands, held {min(holds):.1f}-{max(holds):.1f} s (min radius "
          f"{args.min_radius:g} m); allowed if {' + '.join(names)} keep >= "
          f"{dx.MIN_CLEARANCE} m (wide turn: {dx.WIDE_YAW_GAIN}x yaw rate); cancelled below "
          f"{dx.ABORT_CLEARANCE} m")
    bag = None
    if not args.no_bag:
        bag_path = args.out / "bag"
        if bag_path.exists():
            bag_path = args.out / f"bag_{time.strftime('%H%M%S')}"
        # the recorder's keyboard controls read this terminal: with them input() got EOF (12/06)
        bag = subprocess.Popen(["ros2", "bag", "record", "--disable-keyboard-controls", *BAG_TOPICS,
                                "-o", str(bag_path)],
                               stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                               stderr=subprocess.STDOUT)
        time.sleep(2.0)
        print(f"recording {bag_path}")

    csv_path = args.out / "commands.csv"
    new = not csv_path.exists()
    fcsv = open(csv_path, "a", newline="")
    wr = csv.DictWriter(fcsv, CSV_FIELDS)
    if new:
        wr.writeheader()
    pred_path = args.out / "predictions.pkl"
    preds = pickle.load(open(pred_path, "rb")) if pred_path.exists() else {}
    idx0 = max(preds, default=0)

    pending = list(range(len(cmds)))
    n = 0
    try:
        while pending:
            esc._settle()
            pose = fresh_pose(node)
            if pose is None:
                print("pose lost -- stopping")
                break
            paths = X.rollouts(np.array(pose))
            clr = np.stack([X._clearance_many(x.ravel(), y.ravel(), th.ravel()).reshape(x.shape).min(1)
                            for x, y, th in paths], 1)      # (commands, rollouts) min clearance
            ok = [k for k in pending if clr[k].min() >= dx.MIN_CLEARANCE]
            if not ok:
                print(f"\nnone of the {len(pending)} remaining commands is allowed here "
                      f"({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} deg). Best: " +
                      ", ".join(f"{cmds[k]} {clr[k].min():.2f} m" for k in
                                sorted(pending, key=lambda k: -clr[k].min())[:3]))
                if args.auto:
                    break
                if input("move the rover to open space (joystick), then Enter (q = quit): ").strip() == "q":
                    break
                continue
            k = ok[0]
            vx, wz = cmds[k]
            note = "" if k == pending[0] else f" (instead of {cmds[pending[0]]}, not allowed here)"
            print(f"\n[{len(cmds) - len(pending) + 1}/{len(cmds)}] vx {vx:+.2f} m/s, wz {wz:+.2f} rad/s "
                  f"(commanded radius {abs(vx / wz) if wz else math.inf:.2f} m), held {holds[k]:.1f} s"
                  f"{note}; predicted "
                  "clearance " + ", ".join(f"{nm} {c:.2f}" for nm, c in zip(names, clr[k])) + " m")
            if not args.auto:
                a = input("Enter = drive, s = skip, q = quit: ").strip().lower()
                if a == "q":
                    break
                if a == "s":
                    pending.remove(k)
                    continue
                p2 = fresh_pose(node)     # moved while waiting? check again
                if p2 is None or math.hypot(p2[0] - pose[0], p2[1] - pose[1]) > 0.03 or \
                        abs(math.remainder(p2[2] - pose[2], math.tau)) > math.radians(3):
                    print("the rover moved -- checking again")
                    continue
            t0 = time.time()
            X.hold_s = holds[k]
            outcome, min_clr, held = X.drive(k)
            t1 = time.time()
            p1 = node.pose()
            n += 1
            idx = idx0 + n
            print(f"  {outcome} after {held:.1f} s, min clearance {min_clr:.2f} m")
            row = {"idx": idx, "vx": vx, "wz": wz, "r_cmd": abs(vx / wz) if wz else "",
                   "outcome": outcome, "t_start": f"{t0:.3f}", "t_end": f"{t1:.3f}",
                   "held_s": f"{held:.2f}", "x0": pose[0], "y0": pose[1], "yaw0": pose[2],
                   "min_clearance": f"{min_clr:.3f}"}
            if p1 is not None:
                row.update(x1=p1[0], y1=p1[1], yaw1=p1[2])
            for nm, c in zip(names, clr[k]):
                row[f"pred_clr_{nm}"] = f"{c:.3f}"
            wr.writerow(row)
            fcsv.flush()
            preds[idx] = {"vx": vx, "wz": wz, "pose0": pose, "t_start": t0, "names": names, "ramp_az": ramp_az,
                          "dt": dx.DT, "profile": X.profiles[k],
                          "paths": np.stack([np.stack([x[k], y[k], th[k]], 1) for x, y, th in paths])}
            pickle.dump(preds, open(pred_path, "wb"))
            pending.remove(k)
            if outcome not in ("done",) and not outcome.startswith("cancelled"):
                print(f"stopping: {outcome}")
                break
    except KeyboardInterrupt:
        print("\nCtrl-C -- stopping the rover")
    finally:
        for _ in range(10):
            esc._cmd(0.0, 0.0)
            time.sleep(0.05)
        fcsv.close()
        if bag is not None:
            bag.send_signal(signal.SIGINT)
            try:
                bag.wait(timeout=15)
            except subprocess.TimeoutExpired:
                bag.kill()
        node.destroy_node()
        rclpy.shutdown()
    print(f"\n{n} command(s) driven -> {args.out}\n  analyse: /usr/bin/python3 scripts/dyn_test/analyze_dyn_test.py {args.out}")


if __name__ == "__main__":
    main()
