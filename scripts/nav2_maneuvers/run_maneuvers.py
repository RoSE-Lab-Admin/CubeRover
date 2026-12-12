#!/usr/bin/env python3
"""12/09 Nav2 / MPPI tight-turn maneuver tests on the real rover.

Fixed maneuvers from two start poses (left- and right-hand versions), driven by Nav2
(NavigateToPose) under four configurations, in shuffled order:

  A  today:       MPPI wz_max 0.63 (wz_std 0.3), GridBasedCustom minimum_turning_radius / arc_min_radius
                  1.5, arc_hold_min_radius 1.2, replan at 1 Hz (navigate_recovery.xml)
  B  tight:       wz_max 1.0 (wz_std 0.45), radii 0.8 / 0.8 / 0.6, replan at 1 Hz
  C  tight + replan only when needed (navigate_replan_on_need.xml: goal changed, path blocked or
                  older than 5 s)
  D  C + MPPI models the Pi's rate limiter (rate_limiter_enabled, 0.5 m/s^2 / 0.4 rad/s^2)
  E  D with 0.6 m planner radii (arc_hold 0.45)                                   (round 2)
  F  E but replanning at 1 Hz                                                     (round 2)
Round 2 (defaults): A-D x uturn / turn90 / lane x 2 sides x 1 repeat, and A-F x uturn_t / turn90_t
(0.6 m arcs) x 2 sides x 2 repeats = 24 + 48 = 72 runs.

12/09 turn tests: real radius ~0.9 m at 0.2 m/s / 0.63 rad/s, 0.4-0.55 m at 1.0 rad/s; vx 0.2 with wz
1.0 stays within the motor limit (vx + 0.17 |wz| <= ~0.43 m/s). For every configuration the goal
heading is planned for (GridBasedCustom ignore_goal_heading false) -- reset to nav2_param2.yaml's
value at the end (also on Ctrl-C / errors). The goal checker stays as live (position only, 0.5 m).

Maneuvers, relative to the rover's ACTUAL pose after repositioning (round 2; round 1 used the fixed
start poses, and the rover often started off by 20-60 deg or up to 2 m), mirrored for the right-hand
side; the goal is EXIT_LEG (0.6 m; U-turns 1.2 m, EXIT_LEGS) further along the final heading, so
reaching it within the tolerance means the turn was completed. (Round 2 with 0.6 m for U-turns: MPPI
turned tighter than the plan, cut inside and got within 0.5 m of the goal 60-130 deg short of 180.)
  uturn  turn ends 0.6 m ahead, 1.6 m to the side, facing back (one 0.8 m radius half circle)
  turn90 turn ends 0.8 m ahead, 0.8 m to the side, +90 deg (a 0.8 m radius quarter circle)
  lane   turn ends 1.6 m ahead, 1.0 m to the side, same heading (two ~0.9 m radius arcs)
Every point of the nominal maneuver must have >= PATH_CLEARANCE to the map's walls from where the
rover actually is, else it is repositioned again.

Between runs Nav2 drives the rover back to the start pose with configuration B (not measured).
--manual: instead, the operator drives the rover there with the joystick. The target start pose is
published on /maneuver/start_target (PoseStamped, world frame; show it in RViz) and the maneuver's
nominal path on /maneuver/nominal_path (nav_msgs/Path); Enter starts the run once the maneuver fits
from where the rover is. One spot (MANUAL_SPOT) with a heading per maneuver and side (MANUAL_HEADING),
chosen so every maneuver keeps >= 1.0 m from the walls even 0.25 m / 20 deg off the target.
Each run: a bag (trial topics) in OUT/runs/, a row in OUT/runs.csv. Safety: the trials' safety
watchdog runs; a safety_stop ends the session. The OptiTrack live-pose check runs before each run.

Needs: rover hardware_startup, OptiTrack, `ros2 launch nav2_stack nav2.launch.py` (Nav2 + rover_pose).
    source ~/cuda_end/bin/activate && source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 scripts/nav2_maneuvers/run_maneuvers.py --out ~/AL_scripts/maneuvers_$(date +%m_%d_%H%M) \
        --model ~/AL_scripts/fixed_models/terrain_1209/mlp128_terrain_fixed.pt
"""
import argparse
import csv
import math
import random
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from nav2_stack import autonomous_trials as at
from nav2_stack import bag_check as bc

PLANNER = "GridBasedCustom"
TIGHT_PLAN = {"minimum_turning_radius": 0.8, "arc_min_radius": 0.8, "arc_hold_min_radius": 0.6}
CONFIGS = {
    "A": dict(bt="navigate_recovery.xml", ctrl={}, plan={}),
    "B": dict(bt="navigate_recovery.xml", ctrl={"FollowPath.wz_max": 1.0, "FollowPath.wz_std": 0.45}, plan=TIGHT_PLAN),
    "C": dict(bt="navigate_replan_on_need.xml", ctrl={"FollowPath.wz_max": 1.0, "FollowPath.wz_std": 0.45},
              plan=TIGHT_PLAN),
    "D": dict(bt="navigate_replan_on_need.xml", ctrl={"FollowPath.wz_max": 1.0, "FollowPath.wz_std": 0.45,
                                                     "FollowPath.rate_limiter_enabled": True}, plan=TIGHT_PLAN),
    # round 2: D with 0.6 m planner radii (round 1: D followed 0.8 m plans within 3 cm median / 6 cm 90 %;
    # open loop the rover turns 0.4-0.55 m at 1.0 rad/s)
    "E": dict(bt="navigate_replan_on_need.xml", ctrl={"FollowPath.wz_max": 1.0, "FollowPath.wz_std": 0.45,
                                                     "FollowPath.rate_limiter_enabled": True},
              plan={"minimum_turning_radius": 0.6, "arc_min_radius": 0.6, "arc_hold_min_radius": 0.45}),
    # E, but replanning at 1 Hz: E vs F = does replanning only when needed help on tight turns (as B vs C
    # at 0.8 m without the rate-limiter model)
    "F": dict(bt="navigate_recovery.xml", ctrl={"FollowPath.wz_max": 1.0, "FollowPath.wz_std": 0.45,
                                               "FollowPath.rate_limiter_enabled": True},
              plan={"minimum_turning_radius": 0.6, "arc_min_radius": 0.6, "arc_hold_min_radius": 0.45}),
}
# set for every configuration during the session (the goal heading counts)
# (the goal checker is position-only, PositionGoalChecker: the heading is planned for and measured, not checked)
SESSION_CTRL = {}       # round 1: xy_goal_tolerance 0.25 -> stalls 0.35-0.47 m short; round 2: live 0.5
SESSION_PLAN = {"ignore_goal_heading": False}
# start poses (world frame) for left / right-hand maneuvers; checked against the map at startup
# (round 2: chosen so all three maneuvers fit with PATH_CLEARANCE for any arrival heading within
# +-55 deg -- the rover arrives at the start 20-60 deg off; round 1: (-1.5, -0.3, 0) / (-1.5, 0.7, 0))
STARTS = {"L": (-1.1, 0.8, -math.pi / 2), "R": (0.2, 0.9, math.radians(-75.0))}
MANEUVERS = {"uturn": (0.6, 1.6, math.pi), "turn90": (0.8, 0.8, math.pi / 2), "lane": (1.6, 1.0, 0.0),
             # tight variants (0.6 m radius arcs), run under TIGHT_CONFIGS only
             "uturn_t": (0.5, 1.2, math.pi), "turn90_t": (0.6, 0.6, math.pi / 2)}
NORMAL_MANEUVERS = "uturn,turn90,lane"
TIGHT_MANEUVERS = "uturn_t,turn90_t"
MIN_CLEARANCE = 1.0      # m, rover centre to the nearest occupied map cell (the fixed start poses)
PATH_CLEARANCE = 0.9     # m, every point of the nominal maneuver from the actual start pose
EXIT_LEG = 0.6           # m driven straight on the final heading after the turn (part of the goal)
EXIT_LEGS = {"uturn": 1.2, "uturn_t": 1.2}     # per-maneuver exceptions (see the docstring)
REPOSITION_TRIES = 3
# round 2: repositioning straight to the start ended 0.5 m short (position-only goal checker) with the
# heading a median 60 deg off -> the maneuver often didn't fit, 5/72 runs skipped. Driving first to a
# point LEAD_IN behind the start (along its heading) makes the last stretch line up with the start heading.
LEAD_IN = 1.0            # m, shortened if the point is closer than MIN_CLEARANCE to the map's walls
# --manual: the operator places the rover (12/09: the automatic repositioning kept ending 0.5 m short
# with the heading 60 deg off). World frame, heading in deg (0 = +x, 90 = +y).
MANUAL_SPOT = (-1.4, 0.4)
MANUAL_HEADING = {("L", "uturn"): -90, ("L", "turn90"): -45, ("L", "lane"): -45, ("L", "uturn_t"): -45,
                  ("L", "turn90_t"): 0,
                  ("R", "uturn"): 45, ("R", "turn90"): 90, ("R", "lane"): 0, ("R", "uturn_t"): 45,
                  ("R", "turn90_t"): 90}
RUN_TIMEOUT = 90.0       # s per maneuver
NO_PROGRESS_S = 25.0     # s without getting 0.1 m closer to the goal: cancelled
# U-turns are mostly planned as reverse-then-turn and first move away from the goal (round 2: 25 s
# cancelled some still mid-maneuver)
NO_PROGRESS_BY_MAN = {"uturn": 40.0, "uturn_t": 40.0}


def nominal_path(man):
    """(fwd, lat) points of the nominal left-hand maneuver from (0, 0) heading +fwd, incl. the exit leg."""
    fwd, lat, dth = MANEUVERS[man]
    kind = man.split("_")[0]
    pts = []
    if kind == "uturn":            # straight to fwd, then a half circle of radius lat / 2
        R = lat / 2
        pts += [(fwd * k / 3, 0.0) for k in range(3)]
        pts += [(fwd + R * math.sin(a), R - R * math.cos(a)) for a in [i * math.pi / 8 for i in range(9)]]
    elif kind == "turn90":         # a quarter circle of radius fwd (= lat)
        pts += [(fwd * math.sin(a), lat - lat * math.cos(a)) for a in [i * math.pi / 8 for i in range(5)]]
    else:                          # lane change
        pts += [(fwd * k / 8, lat * (1 - math.cos(math.pi * k / 8)) / 2) for k in range(9)]
    leg = EXIT_LEGS.get(man, EXIT_LEG)
    n = max(3, math.ceil(leg / 0.2))
    pts += [(fwd + leg * k / n * math.cos(dth), lat + leg * k / n * math.sin(dth)) for k in range(1, n + 1)]
    return pts


def to_world(pose, side, fl):
    x0, y0, th0 = pose
    f, l = fl[0], (fl[1] if side == "L" else -fl[1])
    return x0 + f * math.cos(th0) - l * math.sin(th0), y0 + f * math.sin(th0) + l * math.cos(th0)


def goal_of(side, man, pose=None):
    """Goal pose: the end of the exit leg, relative to pose (default: the fixed start pose)."""
    pose = STARTS[side] if pose is None else pose
    fwd, lat, dth = MANEUVERS[man]
    leg = EXIT_LEGS.get(man, EXIT_LEG)
    end = (fwd + leg * math.cos(dth), lat + leg * math.sin(dth))
    x, y = to_world(pose, side, end)
    th = pose[2] + (dth if side == "L" else -dth)
    return x, y, math.atan2(math.sin(th), math.cos(th))


def fits(pose, side, man):
    pts = [to_world(pose, side, fl) for fl in nominal_path(man)]
    return min(map_clearance(pts)) >= PATH_CLEARANCE


def lead_in(side):
    """The point behind the start pose (along its heading) the rover drives to before the start."""
    x, y, th = STARTS[side]
    for d in (LEAD_IN, 0.8, 0.6, 0.4):
        p = (x - d * math.cos(th), y - d * math.sin(th), th)
        if map_clearance([p[:2]])[0] >= MIN_CLEARANCE:
            return p
    return None


def pose_msg(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = "world"
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


def map_clearance(points):
    import numpy as np
    from PIL import Image
    from scipy.ndimage import distance_transform_edt
    share = Path(get_package_share_directory("nav2_stack")) / "maps"
    m = yaml.safe_load(open(share / "map.yaml"))
    img = np.array(Image.open(share / m["image"]))
    res, (ox, oy, _) = m["resolution"], m["origin"]
    dist = distance_transform_edt(img >= 100) * res
    H, W = img.shape
    return [float(dist[H - 1 - int((y - oy) / res), int((x - ox) / res)]) for x, y in points]


def defaults():
    """The live values from nav2_param2.yaml of everything this script changes."""
    cfg = yaml.safe_load(open(Path(get_package_share_directory("nav2_stack")) / "config" / "nav2_param2.yaml"))
    fp = cfg["controller_server"]["ros__parameters"]
    plan = cfg["planner_server"]["ros__parameters"][PLANNER]
    ctrl = {}
    for k in set(SESSION_CTRL) | {k for c in CONFIGS.values() for k in c["ctrl"]}:
        sect, name = k.split(".", 1)
        ctrl[k] = fp[sect][name]
    pl = {k: plan[k] for k in set(SESSION_PLAN) | {k for c in CONFIGS.values() for k in c["plan"]}}
    return ctrl, pl


def apply(node, ctrl, plan):
    for k, v in ctrl.items():
        at.set_controller_param(node, k, v)
    for k, v in plan.items():
        at.set_controller_param(node, f"{PLANNER}.{k}", v, server="planner_server")


def bt_file(name, out):
    """The behavior tree with planner_id = PLANNER (as nav2.launch.py does for the default one)."""
    src = Path(get_package_share_directory("nav2_stack")) / "behavior_trees" / name
    xml = re.sub(r'(<ComputePathToPose\b[^>]*\bplanner_id=")[^"]*(")', rf"\g<1>{PLANNER}\g<2>", src.read_text())
    dst = out / f"bt_{name}"
    dst.write_text(xml)
    return str(dst)


def manual_target(side, man):
    return MANUAL_SPOT[0], MANUAL_SPOT[1], math.radians(MANUAL_HEADING[(side, man)])


class TargetPublisher:
    """Publishes the start target and the nominal maneuver path once a second (transient local, so RViz
    gets them whatever its durability setting). A thread: the main thread blocks in input()."""

    def __init__(self, node):
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node = node
        self.pub_t = node.create_publisher(PoseStamped, "/maneuver/start_target", qos)
        self.pub_p = node.create_publisher(PathMsg, "/maneuver/nominal_path", qos)
        self.lock = threading.Lock()
        self.msgs = None
        self.stop = threading.Event()
        threading.Thread(target=self._loop, daemon=True).start()

    def set(self, pose, side, man):
        t = pose_msg(self.node, *pose)
        path = PathMsg()
        path.header = t.header
        pts = [(pose[0], pose[1])] + [to_world(pose, side, fl) for fl in nominal_path(man)]
        for (x0, y0), (x1, y1) in zip(pts, pts[1:] + [pts[-1]]):
            yaw = math.atan2(y1 - y0, x1 - x0) if (x1, y1) != (x0, y0) else 0.0
            path.poses.append(pose_msg(self.node, x0, y0, yaw))
        with self.lock:
            self.msgs = (t, path)
        self._publish()

    def _publish(self):
        with self.lock:
            if self.msgs is None:
                return
            t, path = self.msgs
            t.header.stamp = path.header.stamp = self.node.get_clock().now().to_msg()
            self.pub_t.publish(t)
            self.pub_p.publish(path)

    def _loop(self):
        while not self.stop.wait(1.0):
            try:
                self._publish()
            except Exception:
                pass


def fresh_pose(node, secs=0.6):
    """The latest pose: spins long enough to drain what queued while blocked in input()."""
    t_end = time.monotonic() + secs
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    return node.pose()


def place_manually(node, tp, side, man):
    """Operator drives the rover to the published target; returns the start pose, 's' or 'q'."""
    tgt = manual_target(side, man)
    tp.set(tgt, side, man)
    print(f"  target on /maneuver/start_target: ({tgt[0]:.2f}, {tgt[1]:.2f}), heading "
          f"{MANUAL_HEADING[(side, man)]} deg (world)", flush=True)
    while True:
        r = ask("  drive the rover to the target, then Enter (s = skip this run, q = quit): ")
        if r in ("s", "q"):
            return r
        p = fresh_pose(node)
        if p is None:
            print("  no pose on /rover/pose -- again", flush=True)
            continue
        d = math.hypot(p[0] - tgt[0], p[1] - tgt[1])
        dyaw = math.degrees(math.remainder(tgt[2] - p[2], math.tau))
        where = f"{d:.2f} m from the target, turn {abs(dyaw):.0f} deg {'left' if dyaw > 0 else 'right'} to match"
        if fits(p, side, man):
            print(f"  OK ({where}; the maneuver is set from where the rover is)", flush=True)
            tp.set(p, side, man)
            return p
        print(f"  the {man} does not fit from here ({where}) -- again", flush=True)


def wait_navigator_active(node, timeout=180.0):
    """bt_navigator accepts goals only once active (its action server exists earlier); polls its
    lifecycle state with a timeout (BasicNavigator's own wait has none)."""
    from lifecycle_msgs.srv import GetState
    cli = node.create_client(GetState, "/bt_navigator/get_state")
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if cli.wait_for_service(timeout_sec=2.0):
            fut = cli.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
            if fut.done() and fut.result() is not None and fut.result().current_state.label == "active":
                return True
        time.sleep(2.0)
    return False


def ask(prompt):
    """input(), with no terminal (EOF) counting as q."""
    try:
        return input(prompt).strip()
    except EOFError:
        return "q"


def drive(nav, node, goal, bt, timeout, no_progress=NO_PROGRESS_S):
    """NavigateToPose to goal (x, y, yaw); returns (outcome, seconds)."""
    t0 = time.monotonic()
    node.safety_stop = False
    if not nav.goToPose(pose_msg(nav, *goal), behavior_tree=bt):
        return "rejected", 0.0
    best, t_best = math.inf, t0
    outcome = None
    while not nav.isTaskComplete():
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.safety_stop:
            nav.cancelTask()
            outcome = "safety_stop"
            break
        p = node.pose()
        if p is not None:
            d = math.hypot(p[0] - goal[0], p[1] - goal[1])
            if d < best - 0.1:
                best, t_best = d, time.monotonic()
        if time.monotonic() - t0 > timeout:
            nav.cancelTask()
            outcome = "timeout"
            break
        if time.monotonic() - t_best > no_progress:
            nav.cancelTask()
            outcome = "no_progress"
            break
    if outcome is None:
        r = nav.getResult()
        outcome = {TaskResult.SUCCEEDED: "reached", TaskResult.CANCELED: "canceled",
                   TaskResult.FAILED: "failed"}.get(r, str(r))
    else:
        while not nav.isTaskComplete():
            rclpy.spin_once(node, timeout_sec=0.1)
    return outcome, time.monotonic() - t0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--model", type=Path, default=None,
                    help="TorchScript dynamics model deployed for the whole session (default: whatever runs)")
    ap.add_argument("--configs", default="ABCD", help="configurations driving --maneuvers")
    ap.add_argument("--maneuvers", default=NORMAL_MANEUVERS, help="driven under every --configs")
    ap.add_argument("--configs-tight", default="ABCDEF", help="configurations driving --tight-maneuvers")
    ap.add_argument("--tight-maneuvers", default=TIGHT_MANEUVERS)
    ap.add_argument("--repeats", type=int, default=1, help="--maneuvers: per configuration, maneuver and side")
    ap.add_argument("--repeats-tight", type=int, default=2, help="--tight-maneuvers: per configuration, maneuver and side")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--manual", action="store_true",
                    help="the operator drives the rover to the start (target published for RViz) instead of Nav2")
    a = ap.parse_args()
    out = a.out.expanduser()
    (out / "runs").mkdir(parents=True, exist_ok=True)

    runs = [(c, m, s, r) for c in a.configs for m in a.maneuvers.split(",") if m for s in STARTS
            for r in range(1, a.repeats + 1)]
    runs += [(c, m, s, r) for c in a.configs_tight for m in a.tight_maneuvers.split(",") if m for s in STARTS
             for r in range(1, a.repeats_tight + 1)]
    unknown = {r[0] for r in runs} - set(CONFIGS) | {r[1] for r in runs} - set(MANEUVERS)
    if unknown:
        sys.exit(f"unknown configurations / maneuvers: {unknown}")
    if min(map_clearance([STARTS[s][:2] for s in STARTS])) < MIN_CLEARANCE:
        sys.exit("a start pose is too close to the map's walls")
    if a.manual:
        bad = [(s, m) for (_, m, s, _) in runs if not fits(manual_target(s, m), s, m)]
    else:
        bad = [(s, m) for s in STARTS for m in {r[1] for r in runs} if not fits(STARTS[s], s, m)]
    if bad:
        sys.exit(f"maneuvers that don't fit from their nominal start pose: {bad}")
    leads = {s: lead_in(s) for s in STARTS}
    print("lead-in points: " + "; ".join(f"{s}: {p[0]:.2f}, {p[1]:.2f}" if p else f"{s}: none"
                                         for s, p in leads.items()), flush=True)
    random.Random(a.seed).shuffle(runs)
    csv_path = out / "runs.csv"
    done = set()
    if csv_path.exists():           # resume: skip runs already recorded
        done = {(r["config"], r["maneuver"], r["side"], int(r["repeat"])) for r in csv.DictReader(open(csv_path))}
    runs = [r for r in runs if r not in done]

    rclpy.init()
    node = at.PoseWatcher("/rover/pose")
    nav = BasicNavigator(node_name="maneuver_navigator")
    if not nav.nav_to_pose_client.wait_for_server(timeout_sec=120.0):
        sys.exit("NavigateToPose not available -- is nav2.launch.py running?")
    if not wait_navigator_active(node):
        sys.exit("bt_navigator did not become active within 3 min -- check nav2.launch.py")
    base_ctrl, base_plan = defaults()
    tp = TargetPublisher(node) if a.manual else None
    bts = {c["bt"]: bt_file(c["bt"], out) for c in CONFIGS.values()}
    watchdog = subprocess.Popen(["ros2", "run", "nav2_stack", "safety_watchdog", "--ros-args",
                                 "-p", "opti_topic:=/rover/pose", "-p", "use_sim_time:=false"],
                                stdin=subprocess.DEVNULL, stdout=open(out / "safety_watchdog.log", "a"),
                                stderr=subprocess.STDOUT, start_new_session=True)
    fcsv = open(csv_path, "a", newline="")
    wr = csv.DictWriter(fcsv, ["idx", "config", "maneuver", "side", "repeat", "outcome", "seconds",
                               "start_x", "start_y", "start_yaw", "goal_x",
                               "goal_y", "goal_yaw", "end_x", "end_y", "end_yaw", "pos_err", "yaw_err_deg",
                               "t_start", "t_end", "bag", "model"])
    if not done:
        wr.writeheader()
    try:
        if a.model is not None:
            at.push_dynamics_mode(node, "neural_network")
            at.push_model_path(node, a.model.expanduser().resolve())
            # the controller refuses a model trained with another history length (kinematics)
            at.set_controller_param(node, "FollowPath.nn_history_steps",
                                    at.model_history_steps(a.model.expanduser().resolve()))
            at.reload_controller(node)
        apply(node, SESSION_CTRL, SESSION_PLAN)
        print(f"{len(runs)} runs to go ({len(done)} already recorded); configurations "
              + "; ".join(f"{k}: {v}" for k, v in CONFIGS.items() if k in a.configs), flush=True)
        for n, (cfg, man, side, rep) in enumerate(runs, 1):
            idx = len(done) + n
            label = f"{idx:02d}_{cfg}_{man}_{side}{rep}"
            print(f"\n[{n}/{len(runs)}] {label}" + ("" if a.manual else f": start near {STARTS[side]}"), flush=True)
            # 1. live pose sane
            rclpy.spin_once(node, timeout_sec=0.5)
            prob = bc.live_pose_problem(node.att, time.monotonic() - node.pose_stamp if node.pose_stamp else None)
            if prob and ask(f"  {prob} -- Enter = continue anyway, q = quit: ") == "q":
                break
            # 2. back to the start pose (not measured), with B's tighter turns: quicker in the small area
            apply(node, base_ctrl, base_plan)
            apply(node, SESSION_CTRL, SESSION_PLAN)
            start = None
            if a.manual:
                start = place_manually(node, tp, side, man)
                if start == "q":
                    break
                if start == "s":
                    print("  skipped", flush=True)
                    continue
            else:
                apply(node, CONFIGS["B"]["ctrl"], CONFIGS["B"]["plan"])
            other = "R" if side == "L" else "L"
            for k in range(0 if a.manual else REPOSITION_TRIES):
                if k > 0:      # a fresh approach: via the other start (the same goal would count as reached)
                    outc, _ = drive(nav, node, STARTS[other], "", RUN_TIMEOUT)
                    if outc == "safety_stop":
                        sys.exit("safety_stop while repositioning -- ending the session")
                if leads[side] is not None:     # line up with the start heading
                    outc, _ = drive(nav, node, leads[side], "", RUN_TIMEOUT)
                    if outc == "safety_stop":
                        sys.exit("safety_stop while repositioning -- ending the session")
                outc, _ = drive(nav, node, STARTS[side], "", RUN_TIMEOUT)
                if outc == "safety_stop":
                    sys.exit("safety_stop while repositioning -- ending the session")
                rclpy.spin_once(node, timeout_sec=0.2)
                p0 = node.pose()
                if p0 is not None and fits(p0, side, man):
                    start = p0
                    break
                print(f"  repositioning: {outc}, the {man} does not fit from here -- again", flush=True)
            if start is None:
                if ask(f"  put the rover near ({STARTS[side][0]:.1f}, {STARTS[side][1]:.1f}) facing "
                       f"{math.degrees(STARTS[side][2]):.0f} deg with the joystick, then Enter "
                       f"(q = quit): ") == "q":
                    break
                rclpy.spin_once(node, timeout_sec=0.2)
                start = node.pose()
                if start is None or not fits(start, side, man):
                    print("  still does not fit -- skipping this run", flush=True)
                    continue
            goal = goal_of(side, man, start)
            print(f"  from ({start[0]:.2f}, {start[1]:.2f}, {math.degrees(start[2]):.0f} deg) to ({goal[0]:.2f}, "
                  f"{goal[1]:.2f}, {math.degrees(goal[2]):.0f} deg)", flush=True)
            # 3. this run's configuration, record, drive
            # from the live values again: the repositioning above ran with B's, and A changes nothing on
            # top (12/09 rounds 1-2: every auto-placed "A" run really ran with B's settings)
            apply(node, base_ctrl, base_plan)
            apply(node, SESSION_CTRL, SESSION_PLAN)
            apply(node, CONFIGS[cfg]["ctrl"], CONFIGS[cfg]["plan"])
            bag_path = out / "runs" / label
            if bag_path.exists():   # a run cut off by Ctrl-C (no CSV row): keep its bag aside, record anew
                k = 1
                while (out / "runs" / f"{label}_aborted{k}").exists():
                    k += 1
                bag_path.rename(out / "runs" / f"{label}_aborted{k}")
            bag = subprocess.Popen(["ros2", "bag", "record", "--disable-keyboard-controls", *at.BAG_TOPICS,
                                    "-o", str(bag_path)], stdin=subprocess.DEVNULL,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
            time.sleep(2.0)
            t0 = time.time()
            bt = "" if CONFIGS[cfg]["bt"] == "navigate_recovery.xml" else bts[CONFIGS[cfg]["bt"]]
            outc, secs = drive(nav, node, goal, bt, RUN_TIMEOUT, NO_PROGRESS_BY_MAN.get(man, NO_PROGRESS_S))
            time.sleep(1.5)
            bag.send_signal(signal.SIGINT)
            try:
                bag.wait(timeout=15)
            except subprocess.TimeoutExpired:
                bag.kill()
            p = node.pose()
            row = dict(idx=idx, config=cfg, maneuver=man, side=side, repeat=rep, outcome=outc, seconds=f"{secs:.1f}",
                       start_x=f"{start[0]:.3f}", start_y=f"{start[1]:.3f}", start_yaw=f"{start[2]:.3f}",
                       goal_x=f"{goal[0]:.3f}", goal_y=f"{goal[1]:.3f}", goal_yaw=f"{goal[2]:.3f}",
                       t_start=f"{t0:.3f}", t_end=f"{time.time():.3f}", bag=bag_path.name,
                       model=str(a.model) if a.model else "")
            if p is not None:
                row.update(end_x=f"{p[0]:.3f}", end_y=f"{p[1]:.3f}", end_yaw=f"{p[2]:.3f}",
                           pos_err=f"{math.hypot(p[0] - goal[0], p[1] - goal[1]):.3f}",
                           yaw_err_deg=f"{math.degrees(abs(math.remainder(p[2] - goal[2], math.tau))):.1f}")
            wr.writerow(row)
            fcsv.flush()
            print(f"  {outc} in {secs:.1f} s" + (f", {float(row['pos_err']):.2f} m / {float(row['yaw_err_deg']):.0f} deg "
                                                f"from the goal" if p is not None else ""), flush=True)
            if outc == "safety_stop":
                print("safety_stop -- ending the session")
                break
    except KeyboardInterrupt:
        print("\nCtrl-C")
        nav.cancelTask()
    finally:
        try:
            apply(node, base_ctrl, base_plan)
            print("Nav2 parameters back to nav2_param2.yaml's values", flush=True)
        except Exception as e:
            print(f"WARNING: could not restore the parameters ({e}) -- restart nav2.launch.py", flush=True)
        fcsv.close()
        if tp is not None:
            tp.stop.set()
        # the whole process group: `ros2 run` alone passes SIGINT on unreliably (12/09 round 1 left the
        # watchdog itself running)
        import os
        try:
            os.killpg(watchdog.pid, signal.SIGINT)
            watchdog.wait(timeout=10)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(watchdog.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        nav.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
