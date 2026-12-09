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

12/09 turn tests: real radius ~0.9 m at 0.2 m/s / 0.63 rad/s, 0.4-0.55 m at 1.0 rad/s; vx 0.2 with wz
1.0 stays within the motor limit (vx + 0.17 |wz| <= ~0.43 m/s). For every configuration the goal
heading is planned for (GridBasedCustom ignore_goal_heading false; goal reached within 0.25 m, the
heading error is measured) -- all of
it is reset to nav2_param2.yaml's values at the end (also on Ctrl-C / errors).

Maneuvers (start -> goal relative to the start pose, mirrored for the right-hand side):
  uturn  0.6 m ahead, 1.6 m to the side, facing back (one 0.8 m radius half circle)
  turn90 0.8 m ahead, 0.8 m to the side, +90 deg (a 0.8 m radius quarter circle)
  lane   1.6 m ahead, 1.0 m to the side, same heading (two ~0.9 m radius arcs)

Between runs Nav2 drives the rover back to the start pose with configuration B (not measured).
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
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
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
}
# set for every configuration during the session (the goal heading counts)
# (the goal checker is position-only, PositionGoalChecker: the heading is planned for and measured, not checked)
SESSION_CTRL = {"goal_checker.xy_goal_tolerance": 0.25}
SESSION_PLAN = {"ignore_goal_heading": False}
# start poses (world frame) for left / right-hand maneuvers; checked against the map at startup
STARTS = {"L": (-1.5, -0.3, 0.0), "R": (-1.5, 0.7, 0.0)}
MANEUVERS = {"uturn": (0.6, 1.6, math.pi), "turn90": (0.8, 0.8, math.pi / 2), "lane": (1.6, 1.0, 0.0)}
MIN_CLEARANCE = 1.0      # m, rover centre to the nearest occupied map cell (start and goal poses)
RUN_TIMEOUT = 90.0       # s per maneuver
NO_PROGRESS_S = 25.0     # s without getting 0.1 m closer to the goal: cancelled


def goal_of(side, man):
    x0, y0, th0 = STARTS[side]
    fwd, lat, dth = MANEUVERS[man]
    s = 1.0 if side == "L" else -1.0
    lat, dth = s * lat, s * dth
    return (x0 + fwd * math.cos(th0) - lat * math.sin(th0), y0 + fwd * math.sin(th0) + lat * math.cos(th0),
            math.atan2(math.sin(th0 + dth), math.cos(th0 + dth)))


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


def drive(nav, node, goal, bt, timeout):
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
        if time.monotonic() - t_best > NO_PROGRESS_S:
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
    ap.add_argument("--configs", default="ABCD")
    ap.add_argument("--maneuvers", default=",".join(MANEUVERS))
    ap.add_argument("--repeats", type=int, default=2, help="per configuration, maneuver and side")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    out = a.out.expanduser()
    (out / "runs").mkdir(parents=True, exist_ok=True)

    poses = [STARTS[s][:2] for s in STARTS] + [goal_of(s, m)[:2] for s in STARTS for m in a.maneuvers.split(",")]
    clr = map_clearance(poses)
    if min(clr) < MIN_CLEARANCE:
        sys.exit(f"start / goal poses too close to the map's walls: {list(zip(poses, clr))}")

    runs = [(c, m, s, r) for c in a.configs for m in a.maneuvers.split(",") for s in STARTS
            for r in range(1, a.repeats + 1)]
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
    base_ctrl, base_plan = defaults()
    bts = {c["bt"]: bt_file(c["bt"], out) for c in CONFIGS.values()}
    watchdog = subprocess.Popen(["ros2", "run", "nav2_stack", "safety_watchdog", "--ros-args",
                                 "-p", "opti_topic:=/rover/pose", "-p", "use_sim_time:=false"],
                                stdin=subprocess.DEVNULL, stdout=open(out / "safety_watchdog.log", "a"),
                                stderr=subprocess.STDOUT)
    fcsv = open(csv_path, "a", newline="")
    wr = csv.DictWriter(fcsv, ["idx", "config", "maneuver", "side", "repeat", "outcome", "seconds", "goal_x",
                               "goal_y", "goal_yaw", "end_x", "end_y", "end_yaw", "pos_err", "yaw_err_deg",
                               "t_start", "t_end", "bag", "model"])
    if not done:
        wr.writeheader()
    try:
        if a.model is not None:
            at.push_dynamics_mode(node, "neural_network")
            at.push_model_path(node, a.model.expanduser().resolve())
            at.reload_controller(node)
        apply(node, SESSION_CTRL, SESSION_PLAN)
        print(f"{len(runs)} runs to go ({len(done)} already recorded); configurations "
              + "; ".join(f"{k}: {v}" for k, v in CONFIGS.items() if k in a.configs), flush=True)
        for n, (cfg, man, side, rep) in enumerate(runs, 1):
            idx = len(done) + n
            goal = goal_of(side, man)
            label = f"{idx:02d}_{cfg}_{man}_{side}{rep}"
            print(f"\n[{n}/{len(runs)}] {label}: start {STARTS[side]}, goal ({goal[0]:.2f}, {goal[1]:.2f}, "
                  f"{math.degrees(goal[2]):.0f} deg)", flush=True)
            # 1. live pose sane
            rclpy.spin_once(node, timeout_sec=0.5)
            prob = bc.live_pose_problem(node.att, time.monotonic() - node.pose_stamp if node.pose_stamp else None)
            if prob and input(f"  {prob} -- Enter = continue anyway, q = quit: ").strip() == "q":
                break
            # 2. back to the start pose (not measured), with B's tighter turns: quicker in the small area
            apply(node, base_ctrl, base_plan)
            apply(node, SESSION_CTRL, SESSION_PLAN)
            apply(node, CONFIGS["B"]["ctrl"], CONFIGS["B"]["plan"])
            outc, _ = drive(nav, node, STARTS[side], "", RUN_TIMEOUT)
            if outc == "safety_stop":
                sys.exit("safety_stop while repositioning -- ending the session")
            if outc != "reached":
                if input(f"  could not drive to the start ({outc}): put the rover at {STARTS[side]} with the "
                         f"joystick, then Enter (q = quit): ").strip() == "q":
                    break
            # 3. this run's configuration, record, drive
            apply(node, CONFIGS[cfg]["ctrl"], CONFIGS[cfg]["plan"])
            bag_path = out / "runs" / label
            bag = subprocess.Popen(["ros2", "bag", "record", "--disable-keyboard-controls", *at.BAG_TOPICS,
                                    "-o", str(bag_path)], stdin=subprocess.DEVNULL,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
            time.sleep(2.0)
            t0 = time.time()
            bt = "" if CONFIGS[cfg]["bt"] == "navigate_recovery.xml" else bts[CONFIGS[cfg]["bt"]]
            outc, secs = drive(nav, node, goal, bt, RUN_TIMEOUT)
            time.sleep(1.5)
            bag.send_signal(signal.SIGINT)
            try:
                bag.wait(timeout=15)
            except subprocess.TimeoutExpired:
                bag.kill()
            p = node.pose()
            row = dict(idx=idx, config=cfg, maneuver=man, side=side, repeat=rep, outcome=outc, seconds=f"{secs:.1f}",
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
        watchdog.send_signal(signal.SIGINT)
        nav.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
