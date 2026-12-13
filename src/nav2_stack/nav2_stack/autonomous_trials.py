#!/usr/bin/env python3
"""
Orchestrates N autonomous exploration trials end-to-end, replacing the manual
4-terminal workflow (repo README): for each trial, calls gp_explorer_gpu.py to
pick + plan a goal (retrying up to 3 times total if a Nav2 service isn't up
yet), then records a bag while path_follower drives to that goal, stopping
the bag once the goal is reached or progress has stalled.

Does NOT reimplement any of gp_explorer's GP/ALC logic, Nav2's path planning,
or path_follower's path-following -- it only sequences and manages the
lifecycle of those existing, unchanged scripts/launch files exactly as you'd
run them manually.

Run via autonomous_trials.launch.py (which also brings up Nav2 exactly once,
persistently, for the whole run) -- not intended to be run standalone, though
it works standalone too if Nav2 is already up elsewhere.
"""

import argparse
import contextlib
import csv
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterValue, ParameterType
from nav2_msgs.srv import ManageLifecycleNodes
from ament_index_python.packages import get_package_share_directory
from nav2_simple_commander.robot_navigator import BasicNavigator

# Every node the two Nav2 lifecycle managers bring up (lifecycle_manager_navigation
# + lifecycle_manager_controller, nav2.launch.py). No amcl
# in this stack (ground-truth pose comes from OptiTrack instead) -- deliberately
# NOT using BasicNavigator.waitUntilNav2Active(), whose default localizer='amcl'
# would hang forever waiting for a node that's never launched. Matches the
# narrower per-node wait path_follower.py already does internally for a subset
# of these (planner_server/controller_server/bt_navigator); this waits for all
# 6, once, before any trial starts.
NAV2_MANAGED_NODES = ["map_server", "planner_server", "controller_server",
                      "behavior_server", "bt_navigator", "waypoint_follower"]
# controller_server alone is managed by this one (see nav2.launch.py)
CONTROLLER_LIFECYCLE_MANAGER = "lifecycle_manager_controller"

# dynamics_retrain (and therefore torch) is imported lazily, inside
# maybe_retrain(), so that retrain_dynamics=false (the default) never requires
# torch to be importable at all -- only opting into retraining does.

XY_GOAL_TOLERANCE = 0.5     # matches nav2_param2.yaml's goal_checker xy_goal_tolerance
STALL_WINDOW_S = 60.0       # no-progress-for-this-long => treat the trial as stuck
MIN_IMPROVEMENT_M = 0.05    # smaller than this doesn't count as "progress" (noise floor)
GP_EXPLORER_MAX_ATTEMPTS = 3
GP_UNCERTAINTY_TIMEOUT = 300      # s, gp_uncertainty.py (normally ~5 s on the GPU)
NO_MOVEMENT_MAX_ATTEMPTS = 3  # retries for a trial that recorded a "no_movement" bag (see wait_for_goal)
BAG_START_DELAY_S = 2.0     # let `ros2 bag record` actually start before commands flow

BAG_TOPICS = [
    "/FitRosey_passive/pose", "/rover/pose", "/dynamic_joint_states", "/cmd_vel",
    "/roseybot_base_controller/cmd_vel_out", "/plan", "/optimal_trajectory",
    "/optimal_trajectory_model", "/imu/data", "/imu/rpy",
]
# --record-markers: also every OptiTrack marker of the rigid body (natnet pub_rigid_body_marker,
# ~120 Hz x 8 points = ~1000 msg/s, so off by default): lets the rigid body -> base_link calibration
# (scripts/rover_calibration) be checked / redone from a trial, and shows mislabelled or moved markers
MARKER_TOPIC_REGEX = r"/FitRosey_passive/marker[0-9]+/pose"
RECORD_MARKERS = False   # set from --record-markers in main()
# --record-camera: also the front mast camera (RealSense colour + depth, compressed), off by default
CAMERA_TOPICS = [
    "/mastcam/front/color/camera_info", "/mastcam/front/color/image_raw/compressed",
    "/mastcam/front/depth/camera_info", "/mastcam/front/depth/image_rect_raw/compressedDepth",
    "/mastcam/front/extrinsics/depth_to_color",
]
RECORD_CAMERA = False    # set from --record-camera in main()
EARLY_GOAL_TRIALS = 4    # --early-goal-clearance: the last bootstrap trial + the first 3 NN trials


def log(msg: str):
    print(f"[autonomous_trials] {msg}", flush=True)


class PoseWatcher(Node):
    """Keeps the latest real OptiTrack pose available for goal-reached / stall
    checks, watches for a safety_watchdog-triggered emergency stop and
    path_follower's authoritative trajectory outcome, and owns persistent
    service clients for pushing live params / cycling the Nav2 lifecycle.

    The clients are owned here (one long-lived node for the whole run)
    rather than shelling out to `ros2 param set` / `ros2 service call` per
    call -- each of those CLI invocations spins up a brand-new DDS
    participant and pays fresh discovery from scratch, which was observed to
    occasionally hang indefinitely with zero diagnostic output right after a
    burst of node churn (bag recorder / waypoint launch / gp_explorer
    processes joining and leaving the ROS graph in quick succession). Reusing
    one already-discovered participant, with an explicit timeout on every
    call, turns that into a bounded, diagnosable failure instead."""

    def __init__(self, opti_topic: str):
        super().__init__("autonomous_trials_pose_watcher")
        self.xy = None
        self.yaw = None
        self.pose_stamp = 0.0    # time.monotonic() of the latest pose (dynamics_explorer)
        self.att = None          # (pitch, roll) rad of the latest pose (dynamics_explorer, terrain)
        self.safety_stop = False
        self.goal_result = None  # None | "succeeded" | "failed"
        self.trial_id = None     # results tagged with another trial's id are ignored
        self.create_subscription(PoseStamped, opti_topic, self._cb, 10)
        self.create_subscription(Bool, "/safety_stop", self._safety_stop_cb, 10)
        self.create_subscription(String, "/trial_goal_result", self._goal_result_cb, 10)
        # path_follower's no-path recoveries (recovery.py), one CSV row each -> recovery.csv
        self.recoveries = []
        self.create_subscription(String, "/trial_recovery", self._recovery_cb, 10)
        self.set_params_client = self.create_client(
            SetParameters, "/controller_server/set_parameters")
        self.planner_params_client = self.create_client(
            SetParameters, "/planner_server/set_parameters")
        # controller_server has its own lifecycle manager (nav2.launch.py), so
        # reloading the dynamics model cycles only it, not the whole stack
        self.manage_nodes_client = self.create_client(
            ManageLifecycleNodes, f"/{CONTROLLER_LIFECYCLE_MANAGER}/manage_nodes")

    def _cb(self, msg: PoseStamped):
        self.xy = (msg.pose.position.x, msg.pose.position.y)
        q = msg.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose_stamp = time.monotonic()
        self.att = (math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))),
                    math.atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y)))

    def pose(self):
        return None if self.xy is None or self.yaw is None else (self.xy[0], self.xy[1], self.yaw)

    def _safety_stop_cb(self, msg: Bool):
        if msg.data:
            self.safety_stop = True

    def _goal_result_cb(self, msg: String):
        # "<result>:<trial_id>" (path_follower's trial_id); a result of another
        # trial (a late one from the previous trial's path_follower) is ignored
        result, _, trial_id = msg.data.partition(":")
        if trial_id and trial_id != self.trial_id:
            log(f"ignoring /trial_goal_result '{msg.data}' (current trial: {self.trial_id})")
            return
        self.goal_result = result

    def _recovery_cb(self, msg: String):
        row, _, trial_id = msg.data.rpartition(":")
        if trial_id and trial_id != self.trial_id:
            return
        self.recoveries.append(row or msg.data)
        log(f"path_follower drive-out recovery: {row or msg.data}")

    def reset_trial_state(self, trial_id=None):
        self.goal_result = None
        self.trial_id = trial_id
        self.recoveries = []


def wait_for_node_active(nav: BasicNavigator, node_name: str, timeout_sec: float = 5.0,
                          max_attempts: int = 60, retry_sec: float = 1.0) -> bool:
    """Bounded-timeout, bounded-retry replacement for BasicNavigator's private
    _waitForNodeToActivate(), which loops forever with NO timeout at all
    (rclpy.spin_until_future_complete with no timeout_sec, inside a
    while-not-active loop with no exit condition) -- if a node's get_state
    call ever fails to resolve cleanly (observed live: an RMW
    response-delivery timeout on planner_server's side), the unbounded
    version gets stuck forever with no way to recover. Same fix as
    path_follower.py's _wait_for_node_active(), duplicated here since this
    runs in a separate process with no shared module. Returns True once
    node_name reports 'active', False if it never does within max_attempts.
    Waits retry_sec between attempts: without it, a node that answers "not
    active yet" (planner_server needs ~30 s to configure) used up all attempts
    in under a second, and the planner parameters set right after were lost
    (the plugin only applies them once active).
    """
    from lifecycle_msgs.srv import GetState
    for attempt in range(max_attempts):
        if attempt:
            time.sleep(retry_sec)
        client = nav.create_client(GetState, f'{node_name}/get_state')
        try:
            if client.wait_for_service(timeout_sec=timeout_sec):
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(nav, future, timeout_sec=timeout_sec)
                result = future.result()
                if result is not None and result.current_state.label == 'active':
                    return True
        finally:
            nav.destroy_client(client)
    return False


def wait_for_nav2_active():
    """Blocks until every Nav2-managed node (both lifecycle managers) reports
    itself active. Nav2 bringup -- especially controller_server, which now
    loads a TorchScript model and may capture a CUDA graph for the deployed
    dynamics model -- can take real time; without this, the very first trial
    can race a stack that isn't actually ready yet and look like a stall."""
    log(f"waiting for Nav2 to fully activate ({', '.join(NAV2_MANAGED_NODES)}) "
        f"-- this can take a while, especially controller_server loading/capturing "
        f"the dynamics model")
    nav = BasicNavigator()
    t0 = time.monotonic()
    for node_name in NAV2_MANAGED_NODES:
        if not wait_for_node_active(nav, node_name):
            log(f"WARNING: {node_name} did not report active in time -- continuing anyway")
        else:
            log(f"  {node_name}: active ({time.monotonic() - t0:.1f}s elapsed)")
    nav.destroy_node()
    log(f"Nav2 fully active after {time.monotonic() - t0:.1f}s")


def wait_for_goal(node: PoseWatcher, goal_xy, label: str, route=None, trial_id=None,
                  stop_on_distance=True, relax=None) -> str:
    """Spins until path_follower reports its authoritative trajectory
    outcome, the real pose is within XY_GOAL_TOLERANCE of goal_xy (a
    secondary/fallback "reached" signal -- see below), no progress has been
    made for STALL_WINDOW_S, or safety_watchdog fires.
    Returns 'reached', 'stalled', 'no_movement', or 'safety_stop'.

    'no_movement' is a stricter subset of 'stalled': not just no improvement
    for the last STALL_WINDOW_S, but no meaningful progress at all across the
    *entire* trial (distance-to-goal never dropped more than
    MIN_IMPROVEMENT_M below its first recorded value). Distinguishes a
    genuine "tried and got stuck partway" stall from "the rover never
    actually moved" (observed live: path_follower's own nav2-readiness wait
    hung -- see path_follower.py's _wait_for_node_active -- so it never even
    issued a goal, and the whole 60s was spent doing nothing). The caller
    uses this to discard the bag and retry the same trial instead of treating
    it as a normal failed-but-attempted trajectory.

    route (waypoint_mode "spiral"): the leg's points; progress is then the
    length still to go along the route (nearest point, searched only a few
    metres ahead -- see spiral.route_remaining) instead of the straight-line
    distance to goal_xy, which does not shrink steadily on a spiral, and the
    distance fallback only counts within the last metre of the route.

    Trusts path_follower's own /trial_goal_result over the distance poll:
    Nav2's internal goToPose result and this function's independent
    re-derivation of "reached" from a coarser, staler pose-topic poll can
    disagree right at the tolerance boundary (observed live: Nav2 reported
    TaskResult.SUCCEEDED while this poll still saw 0.542m > 0.5m and the
    trial was wrongly marked STALLED after burning the full stall window).
    The distance check is kept as a fallback "reached" trigger too -- it can
    only ever fire *correctly* (same 0.5m tolerance Nav2's own goal checker
    uses), so keeping it can't reintroduce that bug, only catch a reached
    goal if /trial_goal_result were ever dropped. stop_on_distance=False turns
    it off (path_follower follow_mode "pose": the rover may pass the goal
    mid-manoeuvre, before it faces the right way).

    relax = (after_s, fn): once the rover has made progress, the first time it then goes
    after_s without MIN_IMPROVEMENT_M of further progress, fn(dist) is called once
    (lawnmower zigzag_heading: drop the arrival-heading rule; the stall window keeps
    running from the same last improvement)."""
    node.reset_trial_state(trial_id)
    relaxed = False
    best_dist = math.inf
    first_dist = None
    last_improve_t = time.monotonic()
    if route is not None:
        from nav2_stack.spiral import route_remaining
        route = np.asarray(route, dtype=float)
        route_cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(route, axis=0).T))])
        route_idx = 0
    log(f"{label}: waiting for goal ({goal_xy[0]:.3f}, {goal_xy[1]:.3f})  "
        f"tolerance={XY_GOAL_TOLERANCE}m  stall_window={STALL_WINDOW_S}s")

    def _made_progress() -> bool:
        return first_dist is not None and best_dist < first_dist - MIN_IMPROVEMENT_M

    n_recoveries = 0
    while True:
        rclpy.spin_once(node, timeout_sec=0.5)
        if node.safety_stop:
            log(f"{label}: SAFETY STOP triggered by safety_watchdog -- aborting")
            return "safety_stop"
        if node.goal_result == "recovery_failed":
            log(f"{label}: path_follower found no path out and the drive-out recovery failed")
            return "recovery_failed"
        if len(node.recoveries) > n_recoveries:
            # a recovery drive moves the rover on purpose (possibly away from the
            # goal): the stall window and the progress baseline start over from where it ended
            n_recoveries = len(node.recoveries)
            last_improve_t = time.monotonic()
            first_dist, best_dist = None, math.inf
        if node.goal_result == "succeeded":
            log(f"{label}: goal reached (path_follower reported TaskResult.SUCCEEDED)")
            return "reached"
        if node.goal_result == "failed":
            log(f"{label}: path_follower reported the trajectory FAILED")
            return "stalled" if _made_progress() else "no_movement"
        if node.xy is not None:
            goal_dist = math.hypot(node.xy[0] - goal_xy[0], node.xy[1] - goal_xy[1])
            dist = goal_dist
            if route is not None:
                dist, route_idx = route_remaining(route, route_cum, node.xy, route_idx)
            if first_dist is None:
                first_dist = dist
                best_dist = dist
            if (stop_on_distance and goal_dist < XY_GOAL_TOLERANCE
                    and (route is None or dist < XY_GOAL_TOLERANCE + 1.0)):
                log(f"{label}: goal reached (dist={goal_dist:.3f}m)")
                return "reached"
            if dist < best_dist - MIN_IMPROVEMENT_M:
                best_dist = dist
                last_improve_t = time.monotonic()
            if (relax is not None and not relaxed and _made_progress()
                    and time.monotonic() - last_improve_t > relax[0]):
                relaxed = True
                log(f"{label}: no progress for {relax[0]:g}s (dist={dist:.3f}m, best "
                    f"{best_dist:.3f}m) -- relaxing")
                relax[1](dist)
        if time.monotonic() - last_improve_t > STALL_WINDOW_S:
            made_progress = _made_progress()
            log(f"{label}: STALLED (best_dist={best_dist:.3f}m, no improvement for "
                f"{STALL_WINDOW_S}s) -- "
                f"{'skipping this trial' if made_progress else 'NO MOVEMENT AT ALL, will retry'}")
            return "stalled" if made_progress else "no_movement"


def start_process(cmd) -> subprocess.Popen:
    log(f"starting: {' '.join(cmd)}")
    return subprocess.Popen(cmd)


def stop_process(proc: subprocess.Popen, name: str, timeout: float = 15.0):
    if proc is None or proc.poll() is not None:
        return
    log(f"stopping {name} (pid={proc.pid})")
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        log(f"{name} did not exit after SIGINT within {timeout}s, killing")
        proc.kill()
        proc.wait()


def read_goal_xy(pose_csv: Path):
    with open(pose_csv) as f:
        reader = csv.reader(f)
        next(reader)  # header: x,y,z
        row = next(reader)
        return float(row[0]), float(row[1])


def next_trial_start_index(bag_dir: Path) -> int:
    """Scans bag_dir for existing bag_NN (and dyn_NN, waypoint_mode dyn) directories (from a previous,
    interrupted run) and returns the next unused trial index, so re-running
    against the same bag_dir resumes/continues numbering instead of
    restarting at bag_01 and overwriting what's already there. initial_bag
    doesn't count (it's bootstrap-only, not numbered). Returns 1 if none
    exist."""
    existing = []
    for p in [*bag_dir.glob("bag_*"), *bag_dir.glob("dyn_*")]:
        m = re.fullmatch(r"(?:bag|dyn)_(\d+)", p.name)
        if m:
            existing.append(int(m.group(1)))
    return max(existing, default=0) + 1


def start_bag(bag_path: Path) -> subprocess.Popen:
    """ros2 bag record of the trial topics into bag_path; returns once it has had
    BAG_START_DELAY_S to start."""
    proc = start_process(["ros2", "bag", "record", *BAG_TOPICS,
                          *(CAMERA_TOPICS if RECORD_CAMERA else []),
                          *(["-e", MARKER_TOPIC_REGEX] if RECORD_MARKERS else []),
                          "-o", str(bag_path)])
    time.sleep(BAG_START_DELAY_S)
    return proc


def run_one_trial(bag_dir: Path, bag_name: str, pose_csv: Path, goal_xy, pose_node, label: str,
                  follow_args=(), route=None, stop_on_distance=True, relax=None) -> str:
    """Returns 'reached', 'stalled', 'no_movement', or 'safety_stop' (see wait_for_goal).
    follow_args: extra waypoint.launch.py arguments (follow_mode, advance_distance);
    route, relax: see wait_for_goal."""
    bag_path = bag_dir / bag_name
    trial_id = f"{label}@{int(time.time())}"  # unique per attempt (see PoseWatcher._goal_result_cb)
    bag_proc = start_bag(bag_path)

    wp_proc = start_process([
        "ros2", "launch", "nav2_stack", "waypoint.launch.py",
        "include_nav2:=false", f"pose_csv:={pose_csv}", f"trial_id:={trial_id}", *follow_args,
    ])

    outcome = None
    try:
        outcome = wait_for_goal(pose_node, goal_xy, label, route, trial_id, stop_on_distance,
                                relax)
    finally:
        stop_process(wp_proc, "waypoint.launch.py")
        stop_process(bag_proc, "ros2 bag record")
        record_recoveries(bag_dir, bag_name, pose_node.recoveries, outcome)
    return outcome


def wait_for_resume(node: PoseWatcher, bag_dir: Path, trial: int):
    """The rover is trapped (no path out, the drive-out recovery failed): the next
    trial would start in the same spot, so wait for the operator. stdin is not a
    terminal under ros2 launch, hence a flag file."""
    flag = bag_dir / "RESUME"
    flag.unlink(missing_ok=True)
    log("=" * 78)
    log(f"PAUSED after trial {trial}: the rover is trapped (no valid path out, recovery failed).")
    log("  Drive it back into the open (joystick), then continue with:")
    log(f"    touch {flag}")
    log("=" * 78)
    t_next = time.monotonic() + 60.0
    while not flag.exists():
        rclpy.spin_once(node, timeout_sec=0.5)
        if time.monotonic() > t_next:
            t_next += 60.0
            log(f"still paused -- touch {flag} to continue")
    flag.unlink(missing_ok=True)
    log(f"resuming after trial {trial}")


def ask_operator(node: PoseWatcher, bag_dir: Path, what: str, problems, stats=None):
    """Something looks faulty (a finished bag's OptiTrack data, or the live pose before a trial):
    pause until the operator answers via bag_check_prompt (see bag_check.py). 'continue' accepts
    this one only; 'stop' ends the run (the bag stays where it is, marked in bag_checks.csv)."""
    from nav2_stack import bag_check as bc
    bc.write_pending(bag_dir, what, list(problems))
    log("=" * 78)
    log(f"PAUSED: {what} looks faulty:")
    for p in problems:
        log(f"  - {p}")
    log("  Decide in a second terminal (ROS sourced):")
    log(f"    ros2 run nav2_stack bag_check_prompt {bag_dir}")
    log(f"  (or: echo continue > {bag_dir / bc.DECISION_FILE}   /   echo stop > ...)")
    log("=" * 78)
    t_next = time.monotonic() + 60.0
    decision = None
    while decision is None:
        rclpy.spin_once(node, timeout_sec=0.5)
        decision = bc.read_decision(bag_dir)
        if decision is None and time.monotonic() > t_next:
            t_next += 60.0
            log(f"still paused on {what} -- ros2 run nav2_stack bag_check_prompt {bag_dir}")
    bc.clear_pending(bag_dir)
    bc.append_check(bag_dir, what, "approved" if decision == "continue" else "rejected",
                    list(problems), stats or {})
    if decision == "stop":
        sys.exit(f"stopped by the operator: {what} looked faulty ({'; '.join(problems)}). It is "
                 f"left in {bag_dir} (marked rejected in {bc.CHECKS_CSV}) -- remove it before "
                 f"resuming in this folder, or it is trained on")
    log(f"operator accepted {what} -- continuing")


def check_finished_bag(node: PoseWatcher, bag_dir: Path, bag_name: str, enabled: bool):
    """--bag-check: OptiTrack sanity check of a just-recorded bag, before anything (gp_uncertainty,
    gp_explorer, retraining) uses it; pauses for the operator if it looks faulty."""
    if not enabled or not (bag_dir / bag_name).exists():
        return
    from nav2_stack import bag_check as bc
    problems, stats = bc.check_bag(bag_dir / bag_name)
    if not problems:
        bc.append_check(bag_dir, bag_name, "ok", [], stats)
        return
    ask_operator(node, bag_dir, bag_name, problems, stats)


def check_live_pose(node: PoseWatcher, bag_dir: Path, label: str, enabled: bool):
    """--bag-check: before a trial drives, the live pose must be recent and roughly level
    (a flipped rigid body otherwise ends up in the bags, 12/06); pauses for the operator."""
    if not enabled:
        return
    from nav2_stack import bag_check as bc
    t_end = time.monotonic() + bc.LIVE_STALE_S
    stamp0 = node.pose_stamp
    while node.pose_stamp == stamp0 and time.monotonic() < t_end:   # a fresh pose
        rclpy.spin_once(node, timeout_sec=0.1)
    age = (time.monotonic() - node.pose_stamp) if node.pose_stamp else None
    problem = bc.live_pose_problem(node.att, age)
    if problem is None:
        return
    ask_operator(node, bag_dir, f"live pose before {label}", [problem])
    rclpy.spin_once(node, timeout_sec=0.5)
    age = (time.monotonic() - node.pose_stamp) if node.pose_stamp else None
    now = bc.live_pose_problem(node.att, age)
    log(f"live pose now: {now or 'ok'}")


def record_recoveries(bag_dir: Path, bag_name: str, rows, outcome):
    """Append path_follower's drive-out recoveries of this trial attempt to
    bag_dir/recovery.csv (times are wall-clock s, bag times are the same clock).
    A no_movement attempt's bag is discarded, its rows stay (outcome column)."""
    if not rows:
        return
    path = bag_dir / "recovery.csv"
    new = not path.exists()
    with open(path, "a") as f:
        if new:
            f.write("bag,attempt_outcome,ok,t_start,t_end,x0,y0,x1,y1,message\n")
        for row in rows:
            f.write(f"{bag_name},{outcome},{row}\n")


@contextlib.contextmanager
def initial_bag_setup(node: PoseWatcher, pattern_mode: bool, live_mode: str):
    """Spiral / lawnmower initial bag (pattern_mode): driven under kinematics, and
    the planner (GridBasedCustom) plans to the goal's heading -- ignore_goal_heading
    and arc_mode_enabled (one arc through the goal, any heading) off. Everything is
    put back afterwards, also if the initial bag raises. No-op otherwise."""
    if not pattern_mode:
        yield
        return
    from nav2_stack.escape import default_planner_id
    import yaml
    planner = default_planner_id()
    cfg = yaml.safe_load(open(Path(get_package_share_directory("nav2_stack")) / "config"
                              / "nav2_param2.yaml"))["planner_server"]["ros__parameters"].get(planner, {})
    restore = {}
    for name, value in (("ignore_goal_heading", False), ("arc_mode_enabled", False)):
        if name not in cfg:
            continue        # stock GridBased: no such param, it plans to the heading anyway
        try:
            set_controller_param(node, f"{planner}.{name}", value, server="planner_server")
            restore[name] = cfg[name]
        except Exception as e:
            log(f"WARNING: could not set {planner}.{name}={value} ({e}) -- the initial bag may "
                f"not arrive lined up with the first leg")
    if restore:
        log(f"initial_bag: {planner} plans to the goal heading "
            f"({', '.join(f'{k}=false' for k in restore)})")
    forced = live_mode != "kinematics"
    if forced:
        log(f"initial_bag: driving it under kinematics (deployed: {live_mode})")
        push_dynamics_mode(node, "kinematics")
        reload_controller(node)
    try:
        yield
    finally:
        for name, value in restore.items():
            try:
                set_controller_param(node, f"{planner}.{name}", bool(value), server="planner_server")
            except Exception as e:
                log(f"WARNING: could not restore {planner}.{name}={value} ({e}) -- restart the "
                    f"launch before relying on the planner")
        if restore:
            log(f"initial_bag: {planner} planner settings restored "
                f"({', '.join(f'{k}={str(v).lower()}' for k, v in restore.items())})")
        if forced:
            log(f"initial_bag: back to {live_mode}")
            push_dynamics_mode(node, live_mode)
            reload_controller(node)


def parse_bool(s: str) -> bool:
    return str(s).strip().lower() in ("true", "1", "yes")


def parse_nav2_param_yaml(text: str) -> dict:
    """Extracts just the fields dynamics_retrain needs from nav2_param2.yaml:
    dynamics_mode/nn_hidden_width (to know what's currently deployed) and the
    linear/fmean/fstd values (always needed for the shared normalizer, and as
    the current linear weights)."""
    def grab_scalar(key, default=None):
        m = re.search(rf"^\s*{re.escape(key)}:\s*\"?([\w.]+)\"?\s*$", text, re.MULTILINE)
        return m.group(1) if m else default

    def grab_array(key, n):
        m = re.search(rf"{re.escape(key)}:\s*\[([^\]]+)\]", text)
        if not m:
            return None
        vals = [float(v) for v in m.group(1).split(",")]
        assert len(vals) == n, f"{key}: expected {n} values, got {len(vals)}"
        return vals

    return {
        "dynamics_mode": grab_scalar("dynamics_mode", "kinematics"),
        "nn_hidden_width": int(grab_scalar("nn_hidden_width", "64")),
        # past cmd_vel_out steps the MLP sees (training must match the controller)
        "nn_history_steps": int(grab_scalar("nn_history_steps", "0")),
        "weight": grab_array("linear_model.weight", 4),
        "bias": grab_array("linear_model.bias", 2),
        "fmean": grab_array("linear_model.fmean", 2),
        "fstd": grab_array("linear_model.fstd", 2),
    }


def with_retries(fn, attempts=3, backoff_s=5.0, label=""):
    last_exc = None
    for attempt in range(1, attempts + 1):
        try:
            fn()
            return
        except Exception as e:
            last_exc = e
            log(f"WARNING: {label} attempt {attempt}/{attempts} failed ({e})")
            if attempt < attempts:
                time.sleep(backoff_s)
    raise RuntimeError(f"{label} failed after {attempts} attempts") from last_exc


def _param_value(value) -> ParameterValue:
    if isinstance(value, bool):
        return ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
    if isinstance(value, int):
        return ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value)
    if isinstance(value, float):
        return ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
    if isinstance(value, str):
        return ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)
    if isinstance(value, (list, tuple)):
        return ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE_ARRAY,
            double_array_value=[float(v) for v in value])
    raise TypeError(f"unsupported parameter value type: {type(value)}")


def set_controller_param(node: PoseWatcher, name: str, value, timeout_sec=15.0,
                          service_wait_sec=10.0, server="controller_server"):
    """Sets a /controller_server parameter (or /planner_server with
    server="planner_server") via a persistent rclpy service client (see
    PoseWatcher docstring for why not `ros2 param set`), with an explicit
    timeout and a bounded retry instead of hanging indefinitely."""
    client = node.planner_params_client if server == "planner_server" else node.set_params_client
    def _do():
        if not client.wait_for_service(timeout_sec=service_wait_sec):
            raise RuntimeError(f"/{server}/set_parameters not available "
                                f"after {service_wait_sec}s")
        req = SetParameters.Request(parameters=[ParameterMsg(name=name, value=_param_value(value))])
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
        if not future.done():
            raise RuntimeError(f"timed out after {timeout_sec}s waiting for response")
        result = future.result()
        if result is None:
            raise RuntimeError(f"service call raised {future.exception()}")
        if not result.results[0].successful:
            raise RuntimeError(f"rejected ({result.results[0].reason})")
    with_retries(_do, label=f"set parameter {name}")


def call_manage_nodes(node: PoseWatcher, command: int, label: str, timeout_sec=180.0,
                       service_wait_sec=15.0):
    """Calls the controller's lifecycle manager (CONTROLLER_LIFECYCLE_MANAGER)
    ManageLifecycleNodes service via a persistent rclpy client (see
    PoseWatcher docstring), with an explicit timeout and a bounded retry.
    timeout_sec is generous (controller_server may need to recapture its CUDA
    graph; a full-stack cycle used to take 30-100 s) but still bounded, so a
    genuine hang is caught and retried instead of blocking forever."""
    def _do():
        if not node.manage_nodes_client.wait_for_service(timeout_sec=service_wait_sec):
            raise RuntimeError(f"/{CONTROLLER_LIFECYCLE_MANAGER}/manage_nodes not available "
                                f"after {service_wait_sec}s")
        req = ManageLifecycleNodes.Request(command=command)
        future = node.manage_nodes_client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
        if not future.done():
            raise RuntimeError(f"timed out after {timeout_sec}s waiting for response")
        result = future.result()
        if result is None:
            raise RuntimeError(f"service call raised {future.exception()}")
        if not result.success:
            raise RuntimeError("returned success=False")
    with_retries(_do, label=label)


def push_linear_params_and_reload(node: PoseWatcher, weight, bias):
    log(f"pushing retrained linear weights into the live controller: "
        f"weight={weight} bias={bias}")
    set_controller_param(node, "FollowPath.linear_model.weight", list(weight))
    set_controller_param(node, "FollowPath.linear_model.bias", list(bias))
    reload_controller(node)


def reload_controller(node: PoseWatcher):
    """Cycles controller_server via its own lifecycle manager's
    ManageLifecycleNodes service (CONTROLLER_LIFECYCLE_MANAGER, RESET=3 then
    STARTUP=0), so it reconstructs NNDynamics fresh (re-reads the .pt file /
    just-pushed linear/dynamics_mode params) -- weights are otherwise only
    ever loaded once at startup. controller_server is the only node that
    manager owns (nav2.launch.py), so the rest of the stack -- planner_server
    alone takes ~27 s to reconfigure -- is not touched.

    Does NOT use direct per-node `ros2 lifecycle set` calls on controller_server
    -- confirmed by trial and error that lifecycle_manager_navigation reacts to
    ANY externally-driven state change on a node it manages (not just a bond
    heartbeat timeout) and starts its own concurrent recovery, racing whatever
    sequence we're mid-way through (observed as "transition not registered"
    errors and the whole process crashing while Nav2 silently self-healed with
    nothing left running to notice). Going through the manager's own official
    control service instead means the manager is the one making the state
    changes, so it has no "unexpected" state to react to."""
    log(f"cycling controller_server via {CONTROLLER_LIFECYCLE_MANAGER} to reload the "
        f"dynamics model (RESET then STARTUP)")
    t0 = time.monotonic()
    call_manage_nodes(node, 3, "RESET")
    call_manage_nodes(node, 0, "STARTUP")
    log(f"controller_server reloaded in {time.monotonic() - t0:.1f}s")


def record_deployed_model(bag_dir: Path, bag_name: str, fs_cfg: dict):
    """Append which model drove this trial to bag_dir/deployed_models.csv
    (train_from_scratch only). Serially that is always the model trained after
    the previous trial, but with --async-training it is the one from two trials
    back, so the analysis scripts read this file instead of assuming."""
    path = bag_dir / "deployed_models.csv"
    new = not path.exists()
    model = fs_cfg["current_weights_path"]
    with open(path, "a") as f:
        if new:
            f.write("bag,dynamics_mode,model\n")
        f.write(f"{bag_name},{'kinematics' if model is None else 'neural_network'},"
                f"{'' if model is None else Path(model).name}\n")


def record_outcome(bag_dir: Path, bag_name: str, outcome: str, goal_xy):
    """Append this trial's outcome to bag_dir/trial_outcomes.csv -- read by
    dynamics_retrain to always train on failed trials and (with
    failure_weighting) weight them up."""
    path = bag_dir / "trial_outcomes.csv"
    new = not path.exists()
    with open(path, "a") as f:
        if new:
            f.write("bag,outcome,goal_x,goal_y\n")
        f.write(f"{bag_name},{outcome},{goal_xy[0]:.4f},{goal_xy[1]:.4f}\n")


def maybe_retrain(node: PoseWatcher, retrain_cfg: dict, bag_dir: Path, new_bag_path: Path):
    if retrain_cfg is None:
        return
    from nav2_stack import dynamics_retrain  # deferred -- see import comment near top of file
    log(f"retraining {retrain_cfg['model_type']}"
        f"{retrain_cfg.get('width', '')}{' terrain' if retrain_cfg['terrain'] else ''} on data "
        f"in {bag_dir} (warm_start={retrain_cfg['warm_start']}, subset={retrain_cfg['subset']})")
    # terrain: never the shared deployed model (that one has no terrain inputs) -- each
    # iteration gets its own file under bag_dir/terrain_weights/, warm-started from
    # the previous one (a blank init before the first)
    terrain_paths = {}
    if retrain_cfg["terrain"]:
        current = retrain_cfg["current_weights_path"]
        terrain_paths = dict(
            warm_start_path=current,
            save_path=retrain_cfg["weights_dir"] /
            f"{model_stem(retrain_cfg['width'], True)}_{new_bag_path.name}.pt")
    try:
        result = dynamics_retrain.retrain(
            bag_dir=bag_dir, new_bag_path=new_bag_path,
            model_type=retrain_cfg["model_type"], width=retrain_cfg.get("width"),
            warm_start=retrain_cfg["warm_start"] and (
                not retrain_cfg["terrain"] or retrain_cfg["current_weights_path"] is not None),
            subset=retrain_cfg["subset"], subset_fraction=retrain_cfg["subset_fraction"],
            fmean=retrain_cfg["fmean"], fstd=retrain_cfg["fstd"],
            failure_weighting=retrain_cfg["failure_weighting"],
            symmetry_augmentation=retrain_cfg["symmetry_augmentation"],
            history_steps=retrain_cfg["history_steps"], terrain=retrain_cfg["terrain"],
            **terrain_paths)
    except Exception as e:
        log(f"WARNING: retrain failed ({e}) -- keeping the currently deployed weights")
        return

    if retrain_cfg["model_type"] == "linear":
        push_linear_params_and_reload(node, result["weight"], result["bias"])
    else:
        log(f"exported retrained mlp to {result['exported_path']}")
        if retrain_cfg["terrain"]:
            retrain_cfg["current_weights_path"] = Path(result["exported_path"])
            push_model_path(node, retrain_cfg["current_weights_path"])
        reload_controller(node)


def push_dynamics_mode(node: PoseWatcher, mode: str):
    log(f"pushing dynamics_mode={mode} into the live controller")
    set_controller_param(node, "FollowPath.dynamics_mode", mode)


def model_history_steps(model_path: Path) -> int:
    """history_steps recorded in a TorchScript model (0 for models without it), read in a
    child python (torch is not imported into this process)."""
    code = ('import torch,sys; m=torch.jit.load(sys.argv[1], map_location="cpu"); '
            'print(int(getattr(m, "history_steps", 0)))')
    out = subprocess.run([sys.executable, "-c", code, str(model_path)], capture_output=True,
                         text=True, env={**os.environ, "CUDA_VISIBLE_DEVICES": ""}, timeout=120)
    if out.returncode != 0:
        sys.exit(f"FATAL: cannot read history_steps of {model_path}: {out.stderr.strip()[-300:]}")
    return int(out.stdout.strip().splitlines()[-1])


def push_model_path(node: PoseWatcher, model_path: Path):
    if not getattr(node, "nn_model_path_declared", False):
        # the controller declares nn_model_path only when it is built in neural_network mode;
        # nav2_param2.yaml starts it on kinematics (12/12). Switch + reload once to declare it
        # (it stays declared across later reloads, whatever the mode).
        log("controller: switching to neural_network once so nn_model_path is declared")
        push_dynamics_mode(node, "neural_network")
        reload_controller(node)
        node.nn_model_path_declared = True
    log(f"pushing nn_model_path={model_path} into the live controller")
    set_controller_param(node, "FollowPath.nn_model_path", str(model_path))


def model_stem(width: int, terrain: bool) -> str:
    """Checkpoint file name prefix: terrain models get their own, so resuming never
    picks up a checkpoint of the other kind."""
    return f"mlp{width}_terrain" if terrain else f"mlp{width}"


def latest_from_scratch_checkpoint(weights_dir: Path, stem: str, label: str = "trial"):
    """Newest {stem}_{label}NN.pt in weights_dir (highest NN), or None. Lets a
    train_from_scratch session in an existing bag_dir resume from the last
    checkpoint instead of going back to kinematics and a blank init (label "bag_"
    for retrain_dynamics' terrain checkpoints)."""
    best, best_n = None, -1
    for p in weights_dir.glob(f"{stem}_{label}*.pt"):
        m = re.fullmatch(rf"{re.escape(stem)}_{label}(\d+)\.pt", p.name)
        if m and int(m.group(1)) > best_n:
            best, best_n = p, int(m.group(1))
    return best


def _from_scratch_retrain_kwargs(fs_cfg: dict, bag_dir: Path, new_bag_path: Path,
                                 save_path: Path, bags=None) -> dict:
    """dynamics_retrain.retrain() arguments for the next from-scratch iteration:
    warm-started from the currently deployed checkpoint, or a blank init if
    there is none yet."""
    return dict(
        bag_dir=bag_dir, new_bag_path=new_bag_path,
        model_type="slip_gp" if fs_cfg["terrain_gp"] else "mlp", width=fs_cfg["width"],
        warm_start=fs_cfg["current_weights_path"] is not None, subset=fs_cfg["subset"],
        subset_fraction=fs_cfg["subset_fraction"],
        fmean=fs_cfg["fmean"], fstd=fs_cfg["fstd"],
        warm_start_path=fs_cfg["current_weights_path"], save_path=save_path,
        failure_weighting=fs_cfg["failure_weighting"],
        symmetry_augmentation=fs_cfg["symmetry_augmentation"],
        history_steps=fs_cfg["history_steps"], bags=bags, terrain=fs_cfg["terrain"])


def deploy_from_scratch(node: PoseWatcher, fs_cfg: dict, model_path: Path):
    is_first = fs_cfg["current_weights_path"] is None
    fs_cfg["current_weights_path"] = Path(model_path)
    push_model_path(node, fs_cfg["current_weights_path"])
    if is_first:
        push_dynamics_mode(node, "neural_network")
    reload_controller(node)


def maybe_train_from_scratch(node: PoseWatcher, fs_cfg: dict, bag_dir: Path, new_bag_path: Path,
                              trial_label: str):
    """Called after every post-bootstrap trial once train_from_scratch is
    active. Retrains (or, on the very first call, trains from a blank init)
    the from-scratch MLP, saving each iteration's weights to its own file
    under bag_dir/from_scratch_weights/ -- the shared deployed model under
    nav2_mppi_controller's share dir is never read from or written to."""
    from nav2_stack import dynamics_retrain  # deferred -- see import comment near top of file
    is_first = fs_cfg["current_weights_path"] is None
    save_path = fs_cfg["weights_dir"] / f"{fs_cfg['stem']}_{trial_label}.pt"
    log(f"train_from_scratch: {'training from a blank init' if is_first else 'continuing'} "
        f"{fs_cfg['stem']} on data in {bag_dir} -> {save_path}")
    try:
        result = dynamics_retrain.retrain(
            **_from_scratch_retrain_kwargs(fs_cfg, bag_dir, new_bag_path, save_path))
    except Exception as e:
        log(f"WARNING: train_from_scratch retrain failed ({e}) -- keeping the "
            f"currently deployed from-scratch weights")
        return

    deploy_from_scratch(node, fs_cfg, Path(result["exported_path"]))


def finished_bags(bag_dir: Path):
    """Every bag directory under bag_dir right now, same selection and order as
    dynamics_retrain.get_bags(). Duplicated here so the async path never
    imports dynamics_retrain (torch) into this process: the training runs in
    its own process and this one should hold no CUDA context of its own."""
    def sort_key(p):
        nums = re.findall(r"\d+", p.name)
        return int(nums[0]) if nums else -1
    return sorted({p.parent for p in bag_dir.rglob("metadata.yaml")}, key=sort_key)


def start_background_from_scratch(fs_cfg: dict, bag_dir: Path, new_bag_path: Path,
                                  trial_label: str) -> dict:
    """--async-training: start the next from-scratch iteration in a background
    process and return right away, so the next trial can be planned and driven
    meanwhile (still on the previously deployed model). Trains on exactly the
    bags finished so far -- the next trial's bag, recorded into the same
    bag_dir while this runs, is never picked up half-written. Writes to a
    .partial file that finish_background_from_scratch() renames, so an
    aborted run never leaves a truncated mlp*_trialNN.pt for the resume logic
    to pick up."""
    from nav2_stack.async_retrain import BackgroundRetrain
    save_path = fs_cfg["weights_dir"] / f"{fs_cfg['stem']}_{trial_label}.pt"
    tmp_path = save_path.with_name(save_path.name + ".partial")
    log_path = fs_cfg["weights_dir"] / f"train_{trial_label}.log"
    bags = finished_bags(bag_dir)
    current = fs_cfg["current_weights_path"]
    job = BackgroundRetrain(
        _from_scratch_retrain_kwargs(fs_cfg, bag_dir, new_bag_path, tmp_path, bags), log_path)
    log(f"async training: {'training from a blank init' if current is None else 'continuing'} "
        f"{fs_cfg['stem']} on {len(bags)} bags -> {save_path.name} in the background "
        f"(log: {log_path}); the next trial drives on "
        f"{'kinematics' if current is None else Path(current).name}")
    return {"job": job, "label": trial_label, "save_path": save_path, "tmp_path": tmp_path}


def finish_background_from_scratch(node: PoseWatcher, fs_cfg: dict, pending):
    """--async-training: wait for the background iteration started after the
    previous trial (if it is still running) and deploy it, so the coming trial
    drives on the model trained through the trial before the one that just
    ended. A failed iteration keeps the currently deployed weights, as in the
    serial path."""
    if pending is None:
        return
    job, label = pending["job"], pending["label"]
    t0 = time.monotonic()
    if not job.done():
        log(f"async training: waiting for {label}'s model (training for {job.elapsed():.0f} s so far)")
    try:
        job.wait()
    except RuntimeError as e:
        pending["tmp_path"].unlink(missing_ok=True)
        log(f"WARNING: async training of {label} failed ({e}) -- keeping the currently "
            f"deployed from-scratch weights")
        return
    waited = time.monotonic() - t0
    os.replace(pending["tmp_path"], pending["save_path"])
    log(f"async training: {label} finished after {job.elapsed():.0f} s "
        f"({f'waited {waited:.0f} s for it' if waited >= 1.0 else 'no waiting'}) -- "
        f"deploying {pending['save_path'].name}")
    deploy_from_scratch(node, fs_cfg, pending["save_path"])


def abort_background_from_scratch(pending):
    if pending is None or pending["job"].done():
        return
    log(f"async training: stopping the unfinished background training of {pending['label']}")
    pending["job"].kill()
    pending["tmp_path"].unlink(missing_ok=True)


SPIRAL_ADVANCE_DISTANCE = 1.5  # m: option A keeps its goal this far ahead of the rover along the leg


def write_pattern_trial(bag_dir: Path, traj_name: str, leg, drive: str, name: str) -> Path:
    """The leg's points for waypoint.launch.py's pose_csv: every
    spiral.WAYPOINT_SPACING m for "waypoints" (spiral option A), the dense leg for
    "path". Kept in bag_dir as <traj_name>_<name>.csv (name: spiral / lawnmower)."""
    pts = (leg.waypoints() if drive == "waypoints"
           else leg.points[-1:] if drive in ZIGZAG_DRIVES else leg.points)
    path = bag_dir / f"{traj_name}_{name}.csv"
    with open(path, "w") as f:
        f.write("x,y,z\n")
        for x, y in pts:
            f.write(f"{x:.4f},{y:.4f},0.0\n")
    return path


ZIGZAG_DRIVES = ("zigzag", "zigzag_heading")


def pattern_follow_args(drive: str, leg, cusp_axis: bool = False):
    """waypoint.launch.py arguments for one spiral / lawnmower leg. cusp_axis: the
    goal yaw (E-W) is also the axis cusps are kept to (--lawnmower-cusp-tolerance)."""
    if drive == "waypoints":
        return ["follow_mode:=goals", f"advance_distance:={SPIRAL_ADVANCE_DISTANCE}"]
    if drive == "zigzag" and not cusp_axis:
        return ["follow_mode:=goals"]
    if drive in ZIGZAG_DRIVES:   # zigzag_heading: the planner arrives within the tolerance of E-W
        return ["follow_mode:=goals", f"goal_yaw:={leg.yaw}"]
    return ["follow_mode:=path"]


def run_gp_explorer(gp_explorer_path: Path, bag_dir: Path, name: str,
                    min_clearance: float = None, max_path_length: float = 0.0,
                    novelty: dict = None) -> bool:
    """novelty (waypoint_mode gp_novel): {weight, model (path or None = kinematics), history,
    terrain, fmean, fstd} -- the controller's current dynamics model, whose inverse predicts the
    commands along every candidate path (command_novelty.py)."""
    nov_args = []
    if novelty is not None:
        nov_args = ["--novelty-weight", f"{novelty['weight']:g}",
                    "--novelty-model", str(novelty["model"]) if novelty["model"] else "kinematics",
                    "--novelty-history", str(int(novelty["history"])),
                    "--novelty-fmean", *[f"{v:.8g}" for v in novelty["fmean"]],
                    "--novelty-fstd", *[f"{v:.8g}" for v in novelty["fstd"]],
                    *(["--novelty-terrain"] if novelty["terrain"] else [])]
        log(f"{name}: gp_novel -- novelty weight {novelty['weight']:g}, commands predicted with "
            f"{Path(novelty['model']).name if novelty['model'] else 'kinematics'}")
    # gp_explorer_gpu.py's own --map default is Path(__file__).resolve().parent.parent
    # / 'maps' / 'map.pgm' -- only correct when run from source. From the
    # installed location that resolves to .../site-packages/maps/map.pgm (wrong).
    # Override explicitly with the real installed path, same fix already
    # applied for pose_csv.
    map_path = Path(get_package_share_directory("nav2_stack")) / "maps" / "map.pgm"
    for attempt in range(1, GP_EXPLORER_MAX_ATTEMPTS + 1):
        log(f"gp_explorer_gpu.py attempt {attempt}/{GP_EXPLORER_MAX_ATTEMPTS} "
            f"(name={name})")
        result = subprocess.run(
            [sys.executable, str(gp_explorer_path), "--bag-dir", str(bag_dir), "--name", name,
             "--map", str(map_path),
             *(["--min-clearance", f"{min_clearance:g}"] if min_clearance else []),
             "--max-path-length", f"{max(max_path_length, 0.0):g}", *nov_args])
        if result.returncode == 0:
            return True
        log(f"attempt {attempt} failed (exit code {result.returncode})")
    return False


def run_gp_uncertainty(script: Path, bag_dir: Path, bag_name: str):
    """Terrain GP's global uncertainty after this trial (gp_uncertainty.py: trains the GP on
    every bag so far and appends a row to bag_dir/gp_uncertainty.csv). A subprocess, so it
    frees the GPU when done. Never fatal: a failure only logs a warning."""
    map_path = Path(get_package_share_directory("nav2_stack")) / "maps" / "map.pgm"
    try:
        result = subprocess.run(
            [sys.executable, str(script), "--bag-dir", str(bag_dir), "--bag", bag_name,
             "--map", str(map_path)], timeout=GP_UNCERTAINTY_TIMEOUT,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        line = next((l for l in result.stdout.splitlines() if l.startswith("[gp_uncertainty]")), None)
        if result.returncode == 0 and line:
            log(line)
        else:
            log(f"WARNING: gp_uncertainty.py failed for {bag_name} (exit {result.returncode}): "
                f"{result.stdout.strip().splitlines()[-1] if result.stdout.strip() else ''}")
    except Exception as e:
        log(f"WARNING: gp_uncertainty.py failed for {bag_name}: {e}")


def load_edge_returns(bag_dir: Path) -> dict:
    """bag_dir/edge_returns.csv: trial -> {lane_y, x_back} of the lawnmower edge-lane return trips
    decided so far (a resumed run keeps its pattern; see check_edge_lane)."""
    path = bag_dir / "edge_returns.csv"
    if not path.exists():
        return {}
    return {int(r["trial"]): {"lane_y": float(r["lane_y"]), "x_back": float(r["x_back"])}
            for r in csv.DictReader(open(path))}


def check_edge_lane(bag_dir: Path, bag_name: str, i: int, edge_eval, edge_returns: dict):
    """After a lawnmower edge lane (trial i): how much of the lane the rover drove close to its
    height (lawnmower.edge_coverage, from the bag); below EDGE_MIN_COVER, trial i + 1 drives it
    straight back (recorded in edge_returns.csv and edge_returns)."""
    from nav2_stack import lawnmower as lmw
    lane_y, x_start, x_far = edge_eval
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from geometry_msgs.msg import PoseStamped as _PS
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=str(bag_dir / bag_name), storage_id=""),
               rosbag2_py.ConverterOptions("", ""))
        r.set_filter(rosbag2_py.StorageFilter(topics=["/rover/pose"]))
        xy = []
        while r.has_next():
            _, raw, _ = r.read_next()
            m = deserialize_message(raw, _PS)
            xy.append((m.pose.position.x, m.pose.position.y))
        cover = lmw.edge_coverage(xy, lane_y, x_start, x_far)
    except Exception as e:
        log(f"WARNING: edge-lane check of {bag_name} failed ({e}) -- no return trip")
        return
    if cover >= lmw.EDGE_MIN_COVER:
        log(f"{bag_name}: edge lane y = {lane_y:.2f} driven well ({cover:.0%} of it within "
            f"{lmw.EDGE_TOL:g} m) -- no return trip")
        return
    edge_returns[i + 1] = {"lane_y": lane_y, "x_back": x_start}
    path = bag_dir / "edge_returns.csv"
    new = not path.exists()
    with open(path, "a") as f:
        if new:
            f.write("trial,after,lane_y,x_back,coverage\n")
        f.write(f"{i + 1},{bag_name},{lane_y:.4f},{x_start:.4f},{cover:.3f}\n")
    log(f"{bag_name}: edge lane y = {lane_y:.2f} only {cover:.0%} driven within {lmw.EDGE_TOL:g} m "
        f"(< {lmw.EDGE_MIN_COVER:.0%}) -- trial {i + 1} drives it back to x = {x_start:.2f}")


TERRAIN_MAP_TIMEOUT = 300.0   # s, one terrain_map.py refresh (CPU)


def deploy_terrain_map(node: PoseWatcher, tm_cfg: dict, bag_dir: Path, label: str, first: bool = False):
    """--terrain-model: the fixed terrain NN with its ground map rebuilt from this run's finished
    bags only (terrain_map.py; flat before any bag), written to bag_dir/terrain_maps/LABEL.pt and
    deployed (controller reload). Same for every waypoint mode, so GP exploration and lawnmower
    runs learn the surface from scratch alike. Never fatal: on a failure the previous map stays."""
    out = bag_dir / "terrain_maps" / f"{label}.pt"
    out.parent.mkdir(parents=True, exist_ok=True)
    has_bags = any(p.is_dir() and (p / "metadata.yaml").exists() for p in bag_dir.iterdir())
    cmd = [sys.executable, "-m", "nav2_stack.terrain_map"]
    cmd += (["refresh", "--model", str(tm_cfg["model"]), "--hparams", str(tm_cfg["hparams"]),
             "--bag-dir", str(bag_dir), "--out", str(out)] if has_bags
            else ["flat", "--model", str(tm_cfg["model"]), "--out", str(out)])
    t0 = time.monotonic()
    status = "ok"
    try:
        result = subprocess.run(cmd, timeout=TERRAIN_MAP_TIMEOUT, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True,
                                env={**os.environ, "CUDA_VISIBLE_DEVICES": ""})   # CPU: GPU is MPPI's
        lines = result.stdout.strip().splitlines()
        line = next((l for l in lines if " -> " in l), lines[-1] if lines else "")
        if result.returncode != 0 or not out.exists():
            status = f"failed (exit {result.returncode})"
            log(f"WARNING: terrain map after {label} failed (exit {result.returncode}): {line} -- "
                f"keeping the deployed map")
        else:
            log(f"terrain map after {label}: {line}")
    except Exception as e:
        status = f"failed ({e})"
        log(f"WARNING: terrain map after {label} failed: {e} -- keeping the deployed map")
    secs = time.monotonic() - t0
    if status == "ok":
        push_model_path(node, out)
        tm_cfg["current"] = out           # the deployed model (gp_novel's command predictor)
        if first:
            push_dynamics_mode(node, "neural_network")
        reload_controller(node)
    path = bag_dir / "terrain_maps.csv"
    new = not path.exists()
    with open(path, "a") as f:
        if new:
            f.write("after,model,seconds,status\n")
        f.write(f"{label},{out if status == 'ok' else ''},{secs:.1f},{status}\n")
    return status == "ok"


DYN_REPOSITION_ATTEMPTS = 3   # waypoint_mode dyn: drives to an open spot before giving up a block


def run_dyn_block(explorer, pose_node, bag_dir: Path, bag_name: str, n: int) -> int:
    """waypoint_mode gp_dyn / dyn: up to n dynamics-exploration trajectories (dynamics_explorer.py)
    recorded into one bag bag_dir/bag_name, each logged to dynamics_exploration.csv. Stops early
    when no candidate is feasible. Returns how many were driven; with none the bag is deleted.
    A safety_stop ends the run, as in a trial."""
    from nav2_stack.dynamics_explorer import append_csv
    bag_path = bag_dir / bag_name
    pose_node.safety_stop = False
    explorer.recording = bag_path
    proc = start_bag(bag_path)
    driven = 0
    try:
        for k in range(1, n + 1):
            row = explorer.run_one()
            append_csv(bag_dir, bag_name, k, row)
            if row.get("outcome") in ("none_feasible", "no_pose"):
                log(f"{bag_name}: dynamics trajectory {k}/{n}: {row['outcome']} "
                    f"({row.get('n_feasible', 0)} feasible) -- ending the block")
                break
            driven += 1
            if row["outcome"] == "safety_stop":
                break
    finally:
        stop_process(proc, "ros2 bag record")
        explorer.recording = None
    if pose_node.safety_stop:
        sys.exit(f"FATAL: safety_stop during dynamics exploration ({bag_name}) -- aborting the run")
    if driven == 0:
        log(f"{bag_name}: no dynamics trajectory driven -- discarding the bag")
        shutil.rmtree(bag_path, ignore_errors=True)
    return driven


def reposition_for_dyn(explorer, pose_node, bag_dir: Path, i: int) -> bool:
    """waypoint_mode dyn: if no dynamics trajectory is feasible where the rover is, drive it
    (Nav2, current dynamics model) to a random open spot. Its bags go to <bag_dir>_reposition,
    so dynamics_retrain / gp_explorer never see them. Returns True once a candidate is feasible."""
    for attempt in range(DYN_REPOSITION_ATTEMPTS + 1):
        pose = pose_node.pose()
        if pose is not None and explorer.feasible(pose)[0]:
            return True
        if attempt == DYN_REPOSITION_ATTEMPTS:
            break
        goal = explorer.open_spot()
        if goal is None:
            log("dynamics exploration: no open spot in the costmap to reposition to")
            return False
        repo_dir = bag_dir.parent / f"{bag_dir.name}_reposition"
        repo_dir.mkdir(parents=True, exist_ok=True)
        name = f"repo_{i:02d}_{attempt + 1}"
        goal_csv = repo_dir / f"{name}_goal.csv"
        goal_csv.write_text(f"x,y,z\n{goal[0]:.4f},{goal[1]:.4f},0.0\n")
        log(f"dynamics exploration: nothing feasible here -- repositioning to ({goal[0]:.2f}, "
            f"{goal[1]:.2f}) (attempt {attempt + 1}/{DYN_REPOSITION_ATTEMPTS}, bag in {repo_dir})")
        outcome = run_one_trial(repo_dir, name, goal_csv, goal, pose_node, name)
        if outcome == "safety_stop":
            sys.exit("FATAL: safety_watchdog triggered an emergency stop while repositioning")
        if outcome == "recovery_failed":
            wait_for_resume(pose_node, bag_dir, i)
    return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag-dir", required=True, type=Path,
                        help="Directory bags are stored in and loaded from")
    parser.add_argument("--n-trajectories", default=25, type=int,
                        help="Number of trials to run (default: 25)")
    parser.add_argument("--opti-topic", default="/rover/pose",
                        help="Ground-truth rover pose topic (default: /rover/pose = base_link, the rover "
                             "centre, from the rover_pose node)")
    parser.add_argument("--retrain-dynamics", default="false", type=parse_bool,
                        help="Retrain the deployed dynamics model after every trial "
                             "(default: false)")
    parser.add_argument("--warm-start", default="true", type=parse_bool,
                        help="Warm-start retraining from the currently deployed weights "
                             "(MLP only -- no-op for linear). Default: true")
    parser.add_argument("--retrain-subset", default="false", type=parse_bool,
                        help="Train on a random subset of prior bags + the new trajectory, "
                             "instead of every bag collected so far. Default: false")
    parser.add_argument("--retrain-subset-fraction", default=0.3, type=float,
                        help="Fraction of prior bags to sample when --retrain-subset is "
                             "true. Default: 0.3")
    parser.add_argument("--train-from-scratch", default="false", type=parse_bool,
                        help="Run the first --from-scratch-n-bootstrap trials under pure "
                             "kinematics, then train a fresh MLP from a blank init on just "
                             "that data and keep updating it after every trial after that. "
                             "Weights are stored per-iteration under bag_dir/from_scratch_weights/ "
                             "and the shared deployed model is never read from or written to. "
                             "Takes over from --retrain-dynamics if both are set. Default: false")
    parser.add_argument("--failure-weighting", default="true", type=parse_bool,
                        help="When retraining (retrain_dynamics or train_from_scratch), weight "
                             "samples from failed trials x2 and no-progress stretches x3 (cap x5) "
                             "in the MLP loss. Default: true")
    parser.add_argument("--symmetry-augmentation", default="false", type=parse_bool,
                        help="When retraining, also train on mirrored copies of the data "
                             "(left/right x0.5, forward/backward x0.25, both x0.25; see "
                             "dynamics_retrain.SYM_WEIGHTS). Default: false")
    parser.add_argument("--async-training", default="false", type=parse_bool,
                        help="train_from_scratch only: train in a background process while the "
                             "next trial is planned and driven, instead of between trials. "
                             "Trial i then drives on the model trained through trial i-2 "
                             "(one trajectory older than serially); if that model isn't done "
                             "when trial i-1 ends, the run waits for it. The first "
                             "--async-serial-trials trials still train serially. Default: false")
    parser.add_argument("--async-serial-trials", default=15, type=int,
                        help="With --async-training: trials 1..N still train serially (between "
                             "trials, so the next trial gets the newest model), because early on "
                             "training is quick and each new trial changes the model the most. "
                             "Async starts from trial N+1. Default: 15")
    parser.add_argument("--terrain-nn", default="false", type=parse_bool,
                        help="With train_from_scratch or retrain_dynamics (MLP): train the terrain "
                             "MLP instead -- OptiTrack pitch/roll as inputs, a lateral output, and "
                             "a GP height map (refit every retrain) for the attitude of MPPI's "
                             "future rollout steps. Checkpoints are kept apart from the plain "
                             "ones. Default: false")
    parser.add_argument("--terrain-gp", default="false", type=parse_bool,
                        help="train_from_scratch only: instead of an MLP, fit kinematics with slip "
                             "learned from the slope -- a second GP maps the GP height map's slope "
                             "(climb along the direction of travel, side slope) to linear and "
                             "angular slip ratios, refit every trial. Takes over from --terrain-nn "
                             "if both are set. Default: false")
    parser.add_argument("--waypoint-mode", default="gp",
                        choices=["gp", "spiral", "lawnmower", "gp_dyn", "dyn", "gp_novel"],
                        help="How each trial's goal is chosen: gp = gp_explorer_gpu.py's "
                             "information-based goal (default); spiral = the next leg of a spiral "
                             "around --spiral-centre (see nav2_stack/spiral.py): one bag per leg, "
                             "from the inner circle to the outside or back in; lawnmower = lanes "
                             "along x joined by S-curves (see nav2_stack/lawnmower.py), one bag per "
                             "lane, up and back down, driven in path mode; gp_dyn = a gp trial, "
                             "then --dyn-ratio dynamics-exploration trajectories (one held [vx, wz] "
                             "command each, nav2_stack/dynamics_explorer.py) in their own bag "
                             "dyn_NN; dyn = dynamics-exploration trajectories only, "
                             "--dyn-block-size per bag dyn_NN (one trial); gp_novel = gp, but "
                             "goals scored by coverage and how new the dynamics-model inputs along "
                             "the path would be (--gp-novelty-weight; nav2_stack/command_novelty.py)")
    parser.add_argument("--gp-novelty-weight", default=0.5, type=float,
                        help="waypoint-mode gp_novel: weight of the novelty term; score = "
                             "(1 - w) x coverage + w x novelty, both rescaled 0..1 over the "
                             "candidates. Default 0.5 (1:1)")
    parser.add_argument("--dyn-select", default="cosine", choices=["cosine", "distance", "random"],
                        help="waypoint-mode gp_dyn / dyn: how the command is chosen among the "
                             "feasible ones: cosine = least similar (cosine) to the NN inputs "
                             "recorded so far; distance = farthest (Euclidean) from them; random. "
                             "Default: cosine")
    parser.add_argument("--dyn-ratio", default=2, type=int,
                        help="waypoint-mode gp_dyn: dynamics trajectories after every gp trial. "
                             "Default: 2")
    parser.add_argument("--dyn-block-size", default=6, type=int,
                        help="waypoint-mode dyn: dynamics trajectories per bag / trial (~ one gp "
                             "trial's driving). Default: 6")
    parser.add_argument("--dyn-min-radius", default=0.3, type=float,
                        help="waypoint-mode gp_dyn / dyn: tightest commanded turn |vx| / |wz| (m) a "
                             "dynamics trajectory may use (the kinematics radius; the real rover "
                             "turns ~4x wider); turns on the spot are never used. Default: 0.3")
    parser.add_argument("--nn-history-steps", default=-1, type=int,
                        help="Past commands in the dynamics NN's input for this run (0 = the current "
                             "command only): models are trained with it and the controller is "
                             "switched to it at startup. -1 = nav2_param2.yaml's nn_history_steps "
                             "(default)")
    parser.add_argument("--gp-max-path-length", default=3.0, type=float,
                        help="waypoint modes gp / gp_dyn: gp_explorer_gpu.py only picks goals whose "
                             "planned path is at most this long (m; --max-path-length). Default 3.0 "
                             "since 12/12 (12/12 runs: same coverage after ~60 m, ~4-5x better at "
                             "30-45 m, twice the turning data); 0 = off")
    parser.add_argument("--terrain-model", default="", type=str,
                        help="A fixed terrain NN (TorchScript, e.g. train_fixed_terrain.py's) driven the "
                             "whole run without retraining; its ground map starts FLAT and is rebuilt "
                             "after every finished bag from this run's bags only (terrain_map.py, "
                             "bag_dir/terrain_maps/). Not with retrain_dynamics / train_from_scratch. "
                             "Default: '' (off)")
    parser.add_argument("--terrain-hparams", default="", type=str,
                        help="--terrain-model: the map GP's fixed hyperparameters (terrain_map.py "
                             "hparams JSON)")
    parser.add_argument("--bag-check", default="true", type=parse_bool,
                        help="OptiTrack sanity check (bag_check.py): the live pose before each trial "
                             "and every finished bag (flipped attitude, missing / sparse pose, jumps, "
                             "gaps); pauses for the operator (ros2 run nav2_stack bag_check_prompt "
                             "BAG_DIR) when something looks faulty. Default: true")
    parser.add_argument("--dyn-hold-s", default=5.0, type=float,
                        help="waypoint-mode gp_dyn / dyn: seconds each command is held. Default: 5")
    parser.add_argument("--spiral-drive", default="path", choices=["path", "waypoints"],
                        help="waypoint-mode spiral: path = drive to the leg's start, then the leg "
                             "itself straight to the controller (FollowPath, no global planner; "
                             "default -- drove the spiral forward in the offline simulator); "
                             "waypoints = waypoints every 1 m along the leg, the goal kept ~1.5 m "
                             "ahead of the rover's progress along it, planned by the global planner "
                             "(often ended up driving the spiral in reverse offline)")
    parser.add_argument("--spiral-radius", default=1.8, type=float,
                        help="waypoint-mode spiral: radius of the inner circle = the tightest turn "
                             "(m). Default: 1.8")
    parser.add_argument("--lawnmower-spacing", default=0.4, type=float,
                        help="waypoint-mode lawnmower: distance between lanes (m). Default: 0.4 "
                             "(since 12/11, was 0.8)")
    parser.add_argument("--lawnmower-drive", default="zigzag_heading",
                        choices=["path", "zigzag", "zigzag_heading"],
                        help="waypoint-mode lawnmower: path = S-curve lanes straight to the "
                             "controller; zigzag = one planned goal per trial, the next "
                             "lane's end on the other side (any arrival heading); zigzag_heading = "
                             "the same, but the planner has to arrive heading E-W (either way) "
                             "within --lawnmower-heading-tolerance (default since 11/21, V6)")
    parser.add_argument("--lawnmower-heading-tolerance", default=20.0, type=float,
                        help="lawnmower-drive zigzag_heading: allowed arrival heading off E-W "
                             "(deg). Default: 20")
    parser.add_argument("--lawnmower-relax-after", default=20.0, type=float,
                        help="lawnmower-drive zigzag_heading: once the rover has made progress, "
                             "this many s without 5 cm more progress toward the goal drop the "
                             "arrival-heading rule (goal_heading_tolerance_deg, goal_approach_length) "
                             "for the rest of the trial (11/23: stalls were shuttles at the goal "
                             "at the wrong angle); per trial in heading_relax.csv. <= 0 = off. "
                             "Default: 20")
    parser.add_argument("--lawnmower-cusp-tolerance", default=30.0, type=float,
                        help="lawnmower-drive zigzag / zigzag_heading: the planner only plans a "
                             "gear change (three-point turn) while the rover points within this "
                             "many deg of E-W, so turns shuffle along the lanes, not N-S across "
                             "them. Default: 30 (V6); < 0: off")
    parser.add_argument("--lawnmower-cusp-start-tolerance", default=60.0, type=float,
                        help="with --lawnmower-cusp-tolerance: reversing the rover right where it "
                             "is (while it moves) may be up to this many deg off E-W (the rover "
                             "reaches planned cusps further turned than planned). Default: 60")
    parser.add_argument("--lawnmower-approach-length", default=0.5, type=float,
                        help="lawnmower-drive zigzag_heading: the last this many m of every plan "
                             "stay within --lawnmower-heading-tolerance (the goal checker stops "
                             "the rover ~0.5 m short of the lane end). Default: 0.5; <= 0: off")
    parser.add_argument("--early-goal-clearance", default=1.25, type=float,
                        help="train_from_scratch + waypoint_mode gp: the last bootstrap trial and "
                             f"the next {EARLY_GOAL_TRIALS - 1} (trials 5-8 with the defaults) only "
                             "take GP goals at least this far (m) from walls and craters "
                             "(gp_explorer --min-clearance, normally 0.75 since 12/10). <= 0 = off. Default: 1.25")
    parser.add_argument("--lawnmower-clearance", default=0.75, type=float,
                        help="waypoint-mode lawnmower: lanes keep at least this far (m) from walls and "
                             "craters in the map. 0.75 since 12/02 (11/24 map: lanes 6/5/5, closest "
                             "lane end 0.80 m from an obstacle; 0.6: 6/6/6, 0.60 m -- the early NN "
                             "models got trapped at the walls). Changes the whole lane pattern: "
                             "resume a run with the value it started with. Default: 0.75")
    parser.add_argument("--record-markers", default="false", type=parse_bool,
                        help="also record every OptiTrack marker of the rigid body in the trial bags "
                             "(calibration check, ~1000 msg/s). Default: false")
    parser.add_argument("--record-camera", default="false", type=parse_bool,
                        help="also record the front mast camera (colour + depth, compressed, with "
                             "camera_info and the depth->colour extrinsics) in the trial bags. "
                             "Default: false")
    parser.add_argument("--lawnmower-cusp-tail", default=-1.0, type=float,
                        help="lawnmower-drive zigzag / zigzag_heading: override GridBasedCustom "
                             "cusp_tail_length (m) for the run; < 0 (default): keep nav2_param2.yaml's "
                             "(0.25 m, after gear changes only, since 11/22)")
    parser.add_argument("--lawnmower-cusp-tail-before", default="false", type=parse_bool,
                        help="with --lawnmower-cusp-tail >= 0: cusp tail also BEFORE a gear change "
                             "(false: only after it -- before it the rover still has momentum). "
                             "Default: false")
    parser.add_argument("--lawnmower-momentum-zone", default=-1.0, type=float,
                        help="lawnmower-drive zigzag / zigzag_heading: override GridBasedCustom "
                             "momentum_zone_length (m) for the run; < 0 (default): keep "
                             "nav2_param2.yaml's (0.4 m since 11/22)")
    parser.add_argument("--lawnmower-free-start-reversal", default="false", type=parse_bool,
                        help="lawnmower-drive zigzag / zigzag_heading: GridBasedCustom "
                             "free_start_reversal -- stopping and reversing the moving rover at "
                             "the start of a replan does not count toward the 2nd-gear-change "
                             "ban (still costs motion_reversal_penalty), so a moving rover can "
                             "plan a 3-point turn instead of a long loop. Default: false")
    parser.add_argument("--path-align", default="auto", choices=["auto", "on", "off", "alternate"],
                        help="PathAlignCritic for every waypoint mode: auto = on for gp (at "
                             "--path-align-weight) and the spiral / lawnmower path drives (at "
                             "--path-drive-align-weight), --lawnmower-path-align for the zigzag "
                             "drives, off for spiral waypoints; on / off = every "
                             "trial; alternate = odd trials on, even trials (and the initial bag) off, "
                             "for an A/B comparison within one run (on/off/alternate use "
                             "--path-align-weight). Every trial's setting is written to "
                             "<bag-dir>/path_align.csv. Default: auto")
    parser.add_argument("--path-align-weight", default=14.0, type=float,
                        help="PathAlignCritic cost_weight for gp trials (auto) and with --path-align "
                             "on/off/alternate. Default: 14 (= --lawnmower-path-align-weight)")
    parser.add_argument("--path-drive-align-weight", default=30.0, type=float,
                        help="PathAlignCritic cost_weight for the spiral / lawnmower path drives "
                             "(path_align auto). Default: 30 (10/30 offline sim: 14 cut ~35 cm inside "
                             "the spiral, 30 ~12 cm)")
    parser.add_argument("--lawnmower-path-align", default="true", type=parse_bool,
                        help="lawnmower-drive zigzag / zigzag_heading: switch PathAlignCritic on "
                             "(pulls MPPI back onto the plan's line) with cost_weight "
                             "--lawnmower-path-align-weight. Default: true (V6)")
    parser.add_argument("--lawnmower-path-align-weight", default=14.0, type=float,
                        help="with --lawnmower-path-align: PathAlignCritic cost_weight for this run "
                             "(nav2_param2.yaml's 30 is tuned for path mode). Default: 14 (stock)")
    parser.add_argument("--spiral-centre-x", default=0.0, type=float)
    parser.add_argument("--spiral-centre-y", default=0.0, type=float)
    parser.add_argument("--from-scratch-n-bootstrap", default=5, type=int,
                        help="Number of initial kinematics-only trials to collect before the "
                             "first from-scratch fit. Default: 5")
    # launch_ros.actions.Node always appends --ros-args (and would append any
    # remappings/params too) to the process's argv, since it assumes the
    # executable parses those via rclpy's standard handling. Strip them before
    # plain argparse sees argv, or it chokes on --ros-args as unrecognized.
    import rclpy.utilities
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    global RECORD_MARKERS, RECORD_CAMERA
    RECORD_MARKERS = args.record_markers
    RECORD_CAMERA = args.record_camera

    bag_dir = args.bag_dir
    bag_dir.mkdir(parents=True, exist_ok=True)

    yaml_path = Path(get_package_share_directory("nav2_stack")) / "config" / "nav2_param2.yaml"
    parsed = parse_nav2_param_yaml(yaml_path.read_text())
    if args.nn_history_steps >= 0 and args.nn_history_steps != parsed["nn_history_steps"]:
        log(f"nn_history_steps {args.nn_history_steps} for this run (nav2_param2.yaml: "
            f"{parsed['nn_history_steps']}): models are trained with it, and the controller is "
            f"switched to it at startup")
        parsed["nn_history_steps"] = args.nn_history_steps
    elif args.nn_history_steps >= 0:
        args.nn_history_steps = -1      # same as the yaml: nothing to switch

    if args.train_from_scratch and args.retrain_dynamics:
        log("WARNING: both --train-from-scratch and --retrain-dynamics are true -- "
            "train_from_scratch takes over, retrain_dynamics is ignored")

    if args.terrain_gp and args.terrain_nn:
        log("WARNING: both --terrain-gp and --terrain-nn are true -- terrain_gp takes over")
        args.terrain_nn = False
    if args.terrain_gp and not args.train_from_scratch:
        log("WARNING: --terrain-gp only applies with --train-from-scratch -- ignored")
        args.terrain_gp = False

    tm_cfg = None
    if args.terrain_model:
        if args.train_from_scratch or args.retrain_dynamics:
            sys.exit("FATAL: --terrain-model drives a fixed model -- not with train_from_scratch / "
                     "retrain_dynamics")
        tm_cfg = {"model": Path(args.terrain_model).expanduser().resolve(),
                  "hparams": Path(args.terrain_hparams).expanduser().resolve() if args.terrain_hparams else None}
        if not tm_cfg["model"].exists():
            sys.exit(f"FATAL: --terrain-model {tm_cfg['model']} does not exist")
        if tm_cfg["hparams"] is None or not tm_cfg["hparams"].exists():
            sys.exit("FATAL: --terrain-model needs --terrain-hparams (terrain_map.py hparams JSON)")
        # the controller refuses a model trained with another history length (kinematics
        # fallback): run the controller at the fixed model's own history (terrain_1209: 4)
        hist = model_history_steps(tm_cfg["model"])
        if args.nn_history_steps >= 0 and args.nn_history_steps != hist:
            sys.exit(f"FATAL: --nn-history-steps {args.nn_history_steps} but {tm_cfg['model'].name} "
                     f"was trained with {hist}")
        if hist != parsed["nn_history_steps"]:
            log(f"terrain model trained with {hist} history steps (nav2_param2.yaml: "
                f"{parsed['nn_history_steps']}): the controller is switched to {hist} at startup")
            parsed["nn_history_steps"] = hist
            args.nn_history_steps = hist

    fs_cfg = None
    if args.train_from_scratch:
        fs_cfg = {
            "width": parsed["nn_hidden_width"],
            "n_bootstrap": args.from_scratch_n_bootstrap,
            "weights_dir": bag_dir / "from_scratch_weights",
            "current_weights_path": None,
            "subset": args.retrain_subset,
            "subset_fraction": args.retrain_subset_fraction,
            "fmean": np.array(parsed["fmean"], dtype=np.float32),
            "fstd": np.array(parsed["fstd"], dtype=np.float32),
            "failure_weighting": args.failure_weighting,
            "symmetry_augmentation": args.symmetry_augmentation,
            "history_steps": parsed["nn_history_steps"],
            "async": args.async_training,
            "async_serial_trials": args.async_serial_trials,
            "terrain": args.terrain_nn,
            "terrain_gp": args.terrain_gp,
            "stem": "slip_gp" if args.terrain_gp else model_stem(parsed["nn_hidden_width"],
                                                                 args.terrain_nn),
        }
        fs_cfg["weights_dir"].mkdir(parents=True, exist_ok=True)
        # a .partial left by an aborted async run is never a usable checkpoint
        for p in fs_cfg["weights_dir"].glob("*.pt.partial"):
            p.unlink()
        fs_cfg["current_weights_path"] = latest_from_scratch_checkpoint(
            fs_cfg["weights_dir"], fs_cfg["stem"])
        if fs_cfg["current_weights_path"] is not None:
            log(f"train_from_scratch enabled, resuming from checkpoint "
                f"{fs_cfg['current_weights_path']}: no kinematics trials, the next trial runs "
                f"on it and training continues from it after every trial")
        else:
            log(f"train_from_scratch enabled: first {fs_cfg['n_bootstrap']} trials (including "
                f"initial_bag) run under kinematics, then {fs_cfg['stem']} trains from a "
                f"blank init on that data and updates every trial after -- weights isolated "
                f"under {fs_cfg['weights_dir']}, shared deployed model untouched")

    if args.async_training:
        if fs_cfg is None:
            log("WARNING: --async-training only applies to --train-from-scratch -- ignored")
        else:
            log(f"async training: trials 1-{args.async_serial_trials} train serially; from trial "
                f"{args.async_serial_trials + 1} on, each from-scratch iteration trains in the "
                f"background during the next trial, so trial i drives on the model trained "
                f"through trial i-2")

    if args.terrain_nn and not (args.train_from_scratch or args.retrain_dynamics):
        log("WARNING: --terrain-nn only applies with --train-from-scratch or "
            "--retrain-dynamics -- ignored")

    retrain_cfg = None
    if args.retrain_dynamics and not args.train_from_scratch:
        if parsed["dynamics_mode"] == "kinematics":
            log("retrain_dynamics=true but dynamics_mode=kinematics in nav2_param2.yaml "
                "-- nothing to retrain, disabling")
        else:
            model_type = "linear" if parsed["dynamics_mode"] == "linear" else "mlp"
            retrain_cfg = {
                "model_type": model_type,
                "width": parsed["nn_hidden_width"] if model_type == "mlp" else None,
                "warm_start": args.warm_start,
                "subset": args.retrain_subset,
                "subset_fraction": args.retrain_subset_fraction,
                "fmean": np.array(parsed["fmean"], dtype=np.float32),
                "fstd": np.array(parsed["fstd"], dtype=np.float32),
                "failure_weighting": args.failure_weighting,
            "symmetry_augmentation": args.symmetry_augmentation,
            "history_steps": parsed["nn_history_steps"],
            "terrain": args.terrain_nn and model_type == "mlp",
            }
            if args.terrain_nn and model_type != "mlp":
                log("WARNING: --terrain-nn only applies to the MLP (dynamics_mode "
                    "neural_network) -- retraining the linear model without it")
            if retrain_cfg["terrain"]:
                retrain_cfg["weights_dir"] = bag_dir / "terrain_weights"
                retrain_cfg["weights_dir"].mkdir(parents=True, exist_ok=True)
                retrain_cfg["current_weights_path"] = latest_from_scratch_checkpoint(
                    retrain_cfg["weights_dir"], model_stem(retrain_cfg["width"], True), "bag_")
            log(f"online retraining enabled: model={model_type}"
                f"{retrain_cfg['width'] or ''}{' terrain' if retrain_cfg['terrain'] else ''}  "
                f"warm_start={args.warm_start}  "
                f"subset={args.retrain_subset} (fraction={args.retrain_subset_fraction})")

    # Same package directory as gp_explorer_gpu.py (source or installed -- this
    # script and gp_explorer_gpu.py are always siblings either way), so this is
    # robust regardless of how autonomous_trials.py itself was invoked.
    pattern = None   # waypoint_mode spiral / lawnmower: {"name", "legs", "drive"}
    if args.waypoint_mode == "spiral":
        from nav2_stack.spiral import Clearance, spiral_legs
        map_yaml = Path(get_package_share_directory("nav2_stack")) / "maps" / "map.yaml"
        legs = spiral_legs(args.spiral_radius, (args.spiral_centre_x, args.spiral_centre_y),
                           Clearance(map_yaml), args.n_trajectories)
        if not legs:
            sys.exit(f"FATAL: no spiral leg of radius {args.spiral_radius} m around "
                     f"({args.spiral_centre_x}, {args.spiral_centre_y}) fits the map")
        pattern = {"name": "spiral", "legs": legs, "drive": args.spiral_drive}
        log(f"waypoint mode spiral: r_min {args.spiral_radius} m around ({args.spiral_centre_x}, "
            f"{args.spiral_centre_y}), drive={args.spiral_drive}; {len(legs)} legs, "
            f"{min(L.length for L in legs):.1f}-{max(L.length for L in legs):.1f} m long")
    elif args.waypoint_mode == "lawnmower":
        from nav2_stack.spiral import Clearance
        from nav2_stack.lawnmower import lawnmower_legs, zigzag_legs, zigzag_start
        map_yaml = Path(get_package_share_directory("nav2_stack")) / "maps" / "map.yaml"
        clearance = Clearance(map_yaml)
        if args.lawnmower_drive == "path":
            legs = lawnmower_legs(clearance, args.n_trajectories, args.lawnmower_spacing,
                                  args.lawnmower_clearance)
            start = None
        else:
            # lane ends pulled in until the rover fits there along E-W (11/23: CraterNE ends at
            # x = 1.00 had no collision-free E-W pose -> "no valid path found")
            end_tol = (args.lawnmower_heading_tolerance if args.lawnmower_drive == "zigzag_heading"
                       else 20.0)
            legs = zigzag_legs(clearance, args.n_trajectories, args.lawnmower_spacing,
                               args.lawnmower_clearance, end_tol)
            start = zigzag_start(clearance, args.lawnmower_spacing, args.lawnmower_clearance,
                                 end_tol)
        if not legs:
            sys.exit(f"FATAL: fewer than 2 lawnmower lanes {args.lawnmower_spacing} m apart fit the map")
        pattern = {"name": "lawnmower", "legs": legs, "drive": args.lawnmower_drive, "start": start}
        per_pass = {}
        for L in legs:
            per_pass[L.pass_no] = L.n_lanes
        how = {"path": "S-curve lane changes, path mode",
               "zigzag": "zigzag: one planned goal per trial, the next lane's end on the other side",
               "zigzag_heading": f"zigzag: one planned goal per trial, the next lane's end on the "
                                 f"other side, arriving within {args.lawnmower_heading_tolerance:.0f} "
                                 f"deg of E-W"}[args.lawnmower_drive]
        log(f"waypoint mode lawnmower: lanes {args.lawnmower_spacing} m apart, shifted by a third "
            f"of that every pass; lanes per pass {list(per_pass.values())}; {how}; {len(legs)} legs, "
            f"{min(L.length for L in legs):.1f}-{max(L.length for L in legs):.1f} m long")

    gp_explorer_path = Path(__file__).resolve().parent / "gp_explorer_gpu.py"
    if not gp_explorer_path.exists():
        sys.exit(f"FATAL: expected to find gp_explorer_gpu.py next to this script "
                  f"at {gp_explorer_path}, but it's not there")
    # gp_explorer_gpu.py writes pose.csv to Path(__file__).resolve().parent.parent /
    # 'pose.csv' -- computed here the identical way (same package, same __file__
    # resolution) so we pass waypoint.launch.py the EXACT path it was written to,
    # rather than relying on waypoint.launch.py's own default (which resolves via
    # the installed share directory and may not match where gp_explorer_gpu.py
    # actually wrote it, depending on whether it's run from source or installed).
    pose_csv = gp_explorer_path.resolve().parent.parent / "pose.csv"
    gp_uncertainty_path = gp_explorer_path.parent / "gp_uncertainty.py"

    rclpy.init()
    pose_node = PoseWatcher(args.opti_topic)
    # drives the rover out of an obstacle before planning the next trial; spins
    # pose_node, which is never added to a persistent executor
    from nav2_stack.escape import Escaper, default_planner_id
    escaper = Escaper(pose_node, pose_node.pose, default_planner_id())
    explorer = None

    def dyn_model():
        """The model dynamics exploration's NN check uses: the deployed from-scratch checkpoint
        (plain, terrain or slip GP), or retrain_dynamics' terrain checkpoint; None = none."""
        if fs_cfg is not None:
            return fs_cfg["current_weights_path"]
        if retrain_cfg is not None and retrain_cfg.get("terrain"):
            return retrain_cfg["current_weights_path"]
        return None
    dyn_terrain = ((fs_cfg is not None and (fs_cfg["terrain"] or fs_cfg["terrain_gp"]))
                   or (retrain_cfg is not None and retrain_cfg["terrain"]))

    def controller_model():
        """gp_novel: the dynamics model the controller runs right now (None = kinematics): the
        deployed from-scratch checkpoint (None in the bootstrap), the fixed terrain model's
        current map, retrain_dynamics' checkpoint, or the yaml's default model."""
        if fs_cfg is not None:
            return fs_cfg["current_weights_path"]
        if tm_cfg is not None:
            return tm_cfg.get("current")
        if retrain_cfg is not None and retrain_cfg.get("current_weights_path") is not None:
            return retrain_cfg["current_weights_path"]
        if parsed["dynamics_mode"] == "neural_network":
            return (Path(get_package_share_directory("nav2_mppi_controller")) / "models" / "ar_mlp"
                    / f"mlp{parsed['nn_hidden_width']}_ar_velocity_teacher.pt")
        return None
    novelty_terrain = dyn_terrain or tm_cfg is not None
    if args.waypoint_mode in ("gp_dyn", "dyn"):
        from nav2_stack.dynamics_explorer import DynamicsExplorer, MIN_CLEARANCE, ABORT_CLEARANCE
        explorer = DynamicsExplorer(pose_node, escaper, bag_dir, parsed["fmean"], parsed["fstd"],
                                    select=args.dyn_select, hold_s=args.dyn_hold_s,
                                    history=parsed["nn_history_steps"],
                                    min_radius=args.dyn_min_radius, terrain=dyn_terrain, log=log)
        log(f"waypoint mode {args.waypoint_mode}: dynamics-exploration trajectories "
            f"({args.dyn_select}, {len(explorer.cands)} candidate commands held "
            f"{args.dyn_hold_s:g} s, none slower than MPPI's deadband or tighter than "
            f"{args.dyn_min_radius:g} m commanded; feasible if kinematics, wide-turn and straight "
            f"kinematics and the current NN "
            f"all keep >= {MIN_CLEARANCE} m from obstacles; cancelled below {ABORT_CLEARANCE} m) -- "
            + (f"{args.dyn_ratio} after every gp trial" if args.waypoint_mode == "gp_dyn"
               else f"{args.dyn_block_size} per trial, no gp trials")
            + ("; terrain model: its own rollout (measured / map pitch and roll, lateral) for the "
               "NN check, and pitch / roll in the selection windows" if dyn_terrain else ""))
        if fs_cfg is None and not (retrain_cfg is not None and retrain_cfg["terrain"]):
            log("WARNING: dynamics exploration without train_from_scratch: no NN check, "
                "kinematics checks only")
    wait_for_nav2_active()
    if args.nn_history_steps >= 0:
        # a startup parameter of the controller (read when NNDynamics is built): set, then reload;
        # a model trained with another history length is refused (kinematics fallback)
        set_controller_param(pose_node, "FollowPath.nn_history_steps", int(args.nn_history_steps))
        reload_controller(pose_node)
        log(f"controller: nn_history_steps = {args.nn_history_steps}")
    # PathAlignCritic keeps MPPI on the line of a path that is not replanned (spiral /
    # lawnmower in path mode, at --path-drive-align-weight 30; nav2_param2.yaml: on at 14).
    # --lawnmower-path-align: also on for the zigzag drives (11/21 V5 test), at its own weight. GP trials: on at
    # --path-align-weight (14, = lawnmower) since 11/22 -- the 11/22 alternate A/B (45 NN trials)
    # found no clear tracking difference (5% slower), and on everywhere keeps GP and lawnmower
    # runs comparable (11/06: weight 30 did worse with GP goals). Live-reconfigurable; the
    # controller_server starts fresh from nav2_param2.yaml with every launch.
    zigzag_align = (pattern is not None and pattern["drive"] in ZIGZAG_DRIVES
                    and args.lawnmower_path_align)
    gp_align = pattern is None
    path_align = gp_align or (pattern is not None and (pattern["drive"] == "path" or zigzag_align))
    if args.path_align != "auto" or gp_align:
        align_weight = float(args.path_align_weight)
    elif zigzag_align:
        align_weight = float(args.lawnmower_path_align_weight)
    else:   # spiral / lawnmower path drive (and spiral waypoints, where it is off)
        align_weight = float(args.path_drive_align_weight)
    try:
        set_controller_param(pose_node, "FollowPath.PathAlignCritic.cost_weight", align_weight)
        set_controller_param(pose_node, "FollowPath.PathAlignCritic.enabled", path_align)
        log(f"PathAlignCritic {'enabled' if path_align else 'disabled'} for waypoint_mode "
            f"{args.waypoint_mode} (cost_weight {align_weight:g}"
            + (", lawnmower_path_align" if zigzag_align else "") + ")"
            + (f"; path_align {args.path_align} sets it per trial" if args.path_align != "auto" else ""))
    except Exception as e:
        log(f"WARNING: could not set FollowPath.PathAlignCritic ({e}) -- is it "
            f"in nav2_param2.yaml's critics list?")

    def set_path_align(trial: int, bag_name: str):
        """PathAlignCritic for this trial (trial 0 = initial bag), recorded in path_align.csv for
        every mode. auto: as set above for the whole run; on / off / alternate: set here."""
        if args.path_align == "auto":
            enabled = path_align
        else:
            enabled = args.path_align == "on" or (args.path_align == "alternate" and trial % 2 == 1)
            try:
                set_controller_param(pose_node, "FollowPath.PathAlignCritic.enabled", enabled)
                log(f"{bag_name}: PathAlignCritic {'on' if enabled else 'off'} (path_align {args.path_align})")
            except Exception as e:
                log(f"WARNING: {bag_name}: could not set PathAlignCritic.enabled={enabled} ({e})")
        path = bag_dir / "path_align.csv"
        new = not path.exists()
        with open(path, "a") as f:
            if new:
                f.write("bag,path_align,cost_weight,mode\n")
            f.write(f"{bag_name},{int(enabled)},{align_weight:g},{args.path_align}\n")
    # lawnmower zigzag_heading: GridBasedCustom only accepts final headings within the
    # tolerance of the goal yaw (either way); --lawnmower-cusp-tolerance: gear changes only
    # near E-W. Put back to -1 when the run ends.
    planner_tols = {}
    if pattern is not None and pattern["drive"] in ZIGZAG_DRIVES:
        if pattern["drive"] == "zigzag_heading":
            planner_tols["goal_heading_tolerance_deg"] = (args.lawnmower_heading_tolerance,
                                                          "arrive within it of E-W")
        if pattern["drive"] == "zigzag_heading" and args.lawnmower_approach_length > 0:
            planner_tols["goal_approach_length"] = (args.lawnmower_approach_length,
                                                    "m before the lane end already within the "
                                                    "arrival tolerance")
        if args.lawnmower_cusp_tolerance >= 0:
            planner_tols["cusp_heading_tolerance_deg"] = (args.lawnmower_cusp_tolerance,
                                                          "gear changes only within it of E-W")
            if args.lawnmower_cusp_start_tolerance >= 0:
                planner_tols["cusp_start_heading_tolerance_deg"] = (
                    args.lawnmower_cusp_start_tolerance,
                    "reversing where the rover is: within it of E-W")
        if args.lawnmower_free_start_reversal:
            planner_tols["free_start_reversal"] = (True, "stopping and reversing the moving rover "
                                                         "does not count toward the 2-gear-change ban")
        # 11/21: shorter turning limits around gear changes for the lawnmower, tail after only
        if args.lawnmower_cusp_tail >= 0:
            planner_tols["cusp_tail_length"] = (args.lawnmower_cusp_tail,
                                                "m without a tight turn at a gear change")
            planner_tols["cusp_tail_before"] = (bool(args.lawnmower_cusp_tail_before),
                                                "cusp tail also before the gear change")
        if args.lawnmower_momentum_zone >= 0:
            planner_tols["momentum_zone_length"] = (args.lawnmower_momentum_zone,
                                                    "m of gentle turning after a stop / gear change")
    # values these go back to when the run ends: nav2_param2.yaml's for params it sets, else off
    planner_restore = {}
    if planner_tols:
        import yaml
        _cfg = yaml.safe_load(open(Path(get_package_share_directory("nav2_stack")) / "config"
                                   / "nav2_param2.yaml"))["planner_server"]["ros__parameters"].get(
                                       default_planner_id(), {})
        for _p, (_v, _w) in planner_tols.items():
            _off = False if isinstance(_v, bool) else -1.0
            _y = _cfg.get(_p, _off)
            planner_restore[_p] = bool(_y) if isinstance(_v, bool) else float(_y)
    heading_tol_set = None
    for pname, (val, what) in planner_tols.items():
        planner = default_planner_id()
        try:
            set_controller_param(pose_node, f"{planner}.{pname}",
                                 val if isinstance(val, bool) else float(val),
                                 server="planner_server")
            heading_tol_set = planner
            log(f"{planner}: {pname}={val:g} ({what})" if not isinstance(val, bool) else
                f"{planner}: {pname}={str(val).lower()} ({what})")
        except Exception as e:
            log(f"WARNING: could not set {planner}.{pname} ({e}) -- the planner needs the "
                f"GridBasedCustom build with it; the zigzag runs without it")

    # --lawnmower-relax-after: the arrival-heading params to drop in a stuck zigzag_heading trial
    # (their run values, put back after that trial)
    relax_params = {}
    if (pattern is not None and pattern["drive"] == "zigzag_heading" and heading_tol_set is not None
            and args.lawnmower_relax_after > 0):
        relax_params = {p: planner_tols[p][0] for p in ("goal_heading_tolerance_deg", "goal_approach_length")
                        if p in planner_tols}
        log(f"arrival heading relaxed (any heading) after {args.lawnmower_relax_after:g}s without "
            f"progress in a trial (heading_relax.csv)")

    live_mode = parsed["dynamics_mode"]   # dynamics_mode the controller runs right now
    if fs_cfg is not None and fs_cfg["current_weights_path"] is not None:
        log(f"train_from_scratch: deploying checkpoint {fs_cfg['current_weights_path']} "
            f"(neural_network) for the first new trial")
        push_model_path(pose_node, fs_cfg["current_weights_path"])
        push_dynamics_mode(pose_node, "neural_network")
        reload_controller(pose_node)
        live_mode = "neural_network"
    elif fs_cfg is not None and parsed["dynamics_mode"] != "kinematics":
        log("train_from_scratch: forcing dynamics_mode=kinematics for the bootstrap phase "
            "(regardless of what nav2_param2.yaml currently has deployed)")
        push_dynamics_mode(pose_node, "kinematics")
        reload_controller(pose_node)
        live_mode = "kinematics"

    if retrain_cfg is not None and retrain_cfg["terrain"]:
        if retrain_cfg["current_weights_path"] is not None:
            log(f"terrain_nn: deploying checkpoint {retrain_cfg['current_weights_path']} for "
                f"the first new trial")
            push_model_path(pose_node, retrain_cfg["current_weights_path"])
            reload_controller(pose_node)
        else:
            log("terrain_nn: no terrain checkpoint in this bag_dir yet -- the deployed (plain) "
                "model drives until the first retrain, which starts from a blank init")

    if tm_cfg is not None:
        log(f"terrain model {tm_cfg['model']} (fixed weights); its map starts from this run's bags "
            f"only (flat before any), rebuilt after every bag")
        if not deploy_terrain_map(pose_node, tm_cfg, bag_dir, "start", first=True):
            sys.exit("FATAL: could not deploy the terrain model's start map")
        live_mode = "neural_network"

    pending = None  # --async-training: the background iteration started after the last trial
    try:
        initial_bag = bag_dir / "initial_bag"
        if not initial_bag.exists():
            origin_csv = bag_dir / "initial_goal.csv"
            if pattern is None:
                log(f"no initial_bag found in {bag_dir} -- collecting one at the origin")
                initial_xy, initial_args = (0.0, 0.0), ()
                with open(origin_csv, "w") as f:
                    f.write("x,y,z\n0.0,0.0,0.0\n")
            else:
                # spiral / lawnmower: drive to the first leg's start and arrive lined
                # up with it (either way round), so trial 1 starts on the leg
                (x0, y0), (x1, y1) = (pattern.get("start") or pattern["legs"][0].points)[:2]
                d = math.hypot(x1 - x0, y1 - y0)
                initial_xy, initial_args = (x0, y0), ("follow_mode:=pose",)
                log(f"no initial_bag found in {bag_dir} -- collecting one by driving to the "
                    f"first {pattern['name']} leg's start ({x0:.2f}, {y0:.2f}), lined up with it")
                with open(origin_csv, "w") as f:
                    f.write(f"x,y,z\n{x0:.4f},{y0:.4f},0.0\n"
                            f"{x0 + (x1 - x0) / d:.4f},{y0 + (y1 - y0) / d:.4f},0.0\n")
            check_live_pose(pose_node, bag_dir, "initial_bag", args.bag_check)
            set_path_align(0, "initial_bag")
            with initial_bag_setup(pose_node, pattern is not None, live_mode):
                for attempt in range(1, NO_MOVEMENT_MAX_ATTEMPTS + 1):
                    outcome = run_one_trial(bag_dir, "initial_bag", origin_csv, initial_xy, pose_node,
                                            "initial_bag", initial_args,
                                            stop_on_distance=pattern is None)
                    if outcome != "no_movement":
                        break
                    log(f"initial_bag: no movement detected (attempt {attempt}/"
                        f"{NO_MOVEMENT_MAX_ATTEMPTS}) -- discarding {initial_bag} and retrying")
                    shutil.rmtree(initial_bag, ignore_errors=True)
                else:
                    log(f"initial_bag: no movement detected {NO_MOVEMENT_MAX_ATTEMPTS} times in a "
                        f"row -- giving up, treating as a normal stall")
                    outcome = "stalled"

            if outcome == "recovery_failed":
                outcome = "stalled"   # trapped; trial 1's pre-explorer escape / recovery takes over
            record_outcome(bag_dir, "initial_bag", outcome, initial_xy)
            if outcome != "safety_stop":
                check_finished_bag(pose_node, bag_dir, "initial_bag", args.bag_check)
            run_gp_uncertainty(gp_uncertainty_path, bag_dir, "initial_bag")
            if tm_cfg is not None:
                deploy_terrain_map(pose_node, tm_cfg, bag_dir, "initial_bag")
            if fs_cfg is not None:
                record_deployed_model(bag_dir, "initial_bag", fs_cfg)
            if outcome == "reached":
                log("initial_bag: waypoint reached")
            elif outcome == "safety_stop":
                sys.exit("FATAL: safety_watchdog triggered an emergency stop during "
                         "initial_bag -- aborting entire run. Check the waypoint.launch.py "
                         "log for the safety_watchdog diagnostic message.")
            else:
                log("initial_bag: FAILED to reach waypoint (stalled)")
            maybe_retrain(pose_node, retrain_cfg, bag_dir, initial_bag)
        else:
            log(f"found existing {initial_bag}, skipping bootstrap")

        start_i = next_trial_start_index(bag_dir)
        if start_i > 1:
            log(f"found existing bags up to bag_{start_i - 1:02d} in {bag_dir} -- resuming "
                f"at trial {start_i} (target is {args.n_trajectories} total) instead of "
                f"restarting from trial 1")
        if start_i > args.n_trajectories:
            log(f"{start_i - 1} bags already exist, meeting or exceeding the "
                f"{args.n_trajectories}-trial target -- nothing new to run")

        n_success = 0
        n_run = 0
        edge_returns = load_edge_returns(bag_dir)   # lawnmower: trial -> edge-lane return trip
        for i in range(start_i, args.n_trajectories + 1):
            n_run += 1
            traj_name = f"traj_{i:02d}"
            # waypoint_mode dyn: the trial is a block of dynamics trajectories, bag dyn_NN
            bag_name = f"{'dyn' if args.waypoint_mode == 'dyn' else 'bag'}_{i:02d}"
            log(f"=== trial {i}/{args.n_trajectories} ({traj_name}) ===")
            check_live_pose(pose_node, bag_dir, f"trial {i}", args.bag_check)
            set_path_align(i, bag_name)

            bag_path = bag_dir / bag_name
            edge_eval = None   # lawnmower edge lane: (lane y, x start, x far) to check afterwards
            for attempt in range(1, NO_MOVEMENT_MAX_ATTEMPTS + 1):
                # a rover left in an obstacle by the last trial would make
                # gp_explorer find no path from it at all -- drive it out
                # first (toward the arena centre; see escape.py)
                ok, msg = escaper.run((0.0, 0.0))
                if msg != "not stuck":
                    log(f"pre-explorer escape: {'freed' if ok else 'not freed'} ({msg})")
                if args.waypoint_mode == "dyn":
                    explorer.set_model(dyn_model())
                    if reposition_for_dyn(explorer, pose_node, bag_dir, i):
                        p0 = pose_node.pose()
                        goal_xy = (p0[0], p0[1]) if p0 is not None else (math.nan, math.nan)
                        n_dyn = run_dyn_block(explorer, pose_node, bag_dir, bag_name,
                                              args.dyn_block_size)
                        outcome = "reached" if n_dyn else "no_movement"
                    else:
                        log(f"{traj_name}: no feasible dynamics trajectory, even after repositioning")
                        goal_xy, outcome = (math.nan, math.nan), "no_movement"
                elif pattern is not None:
                    # lawnmower zigzag: edge-lane return trips (edge_returns) are extra trials --
                    # the pattern's leg index skips them, and after an odd number of them the
                    # rover is at the other end of the lanes, so the legs run mirrored
                    zigzag = pattern["name"] == "lawnmower" and pattern["drive"] in ZIGZAG_DRIVES
                    n_ret = sum(1 for t in edge_returns if t < i) if zigzag else 0
                    ret = edge_returns.get(i) if zigzag else None
                    leg = None
                    if ret is None:
                        k = (i - 1 - n_ret) % len(pattern["legs"])
                        leg = pattern["legs"][k]
                        if n_ret % 2 and getattr(leg, "ends", None) is not None:
                            from nav2_stack.lawnmower import mirror_leg
                            leg = mirror_leg(leg, pattern["legs"][k - 1] if k > 0 else None)
                        follow_args = pattern_follow_args(pattern["drive"], leg, args.lawnmower_cusp_tolerance >= 0)
                        route = None if pattern["drive"] in ZIGZAG_DRIVES else leg.points
                    if ret is not None or (getattr(leg, "edge", False) and pattern["drive"] in ZIGZAG_DRIVES):
                        # lawnmower edge lane (or its return trip): an explicit path from where
                        # the rover is onto the lane and along it (lawnmower.edge_path), followed
                        # by the controller -- not planned (see lawnmower.EDGE_LANES)
                        from nav2_stack.lawnmower import edge_path
                        for _ in range(10):
                            rclpy.spin_once(pose_node, timeout_sec=0.05)
                        p0 = pose_node.pose()
                        lane_y, x_to = (ret["lane_y"], ret["x_back"]) if ret is not None else \
                            (leg.points[-1][1], leg.points[-1][0])
                        start = (p0[0], p0[1]) if p0 is not None else (leg.points[0] if leg else (x_to, lane_y))
                        route = edge_path(start, lane_y, x_to)
                        trial_csv = bag_dir / f"{traj_name}_{pattern['name']}.csv"
                        with open(trial_csv, "w") as f:
                            f.write("x,y,z\n")
                            for x, y in route:
                                f.write(f"{x:.4f},{y:.4f},0.0\n")
                        follow_args = ["follow_mode:=path"]
                        log(f"{traj_name}: {'edge lane RETURN trip' if ret is not None else 'edge lane'} "
                            f"as an explicit path ({len(route)} points) from ({start[0]:.2f}, "
                            f"{start[1]:.2f}) along y = {lane_y:.2f} to x = {x_to:.2f}")
                    else:
                        trial_csv = write_pattern_trial(bag_dir, traj_name, leg, pattern["drive"],
                                                        pattern["name"])
                    goal_xy = route[-1] if ret is not None else leg.points[-1]
                    if leg is not None:
                        what = (f"spiral leg {i} {leg.direction}, r {leg.r0:.2f} -> {leg.r1:.2f} m"
                                if pattern["name"] == "spiral" else f"lawnmower {leg.label}"
                                + (" (mirrored after an edge-lane return trip)" if n_ret % 2 else ""))
                        log(f"{traj_name}: {what}, {leg.length:.1f} m, from ({leg.points[0][0]:.2f}, "
                            f"{leg.points[0][1]:.2f}) to ({goal_xy[0]:.2f}, {goal_xy[1]:.2f})")
                    # an edge lane driven badly gets one return trip as the next trial (below)
                    edge_eval = ((leg.ends[0], leg.points[0][0], leg.points[-1][0])
                                 if zigzag and leg is not None and leg.edge else None)
                    relax, relax_state = None, {"t0": time.monotonic()}
                    if relax_params:
                        def _relax(dist, st=relax_state):
                            st.update(t=time.monotonic() - st["t0"], dist=dist)
                            for p in relax_params:
                                try:
                                    set_controller_param(pose_node, f"{heading_tol_set}.{p}",
                                                         -1.0 if p == "goal_heading_tolerance_deg" else 0.0,
                                                         server="planner_server")
                                except Exception as e:
                                    log(f"WARNING: could not relax {heading_tol_set}.{p} ({e})")
                            log(f"{traj_name}: arrival heading relaxed (any heading) for the rest of "
                                f"this trial")
                        relax = (args.lawnmower_relax_after, _relax)
                    try:
                        outcome = run_one_trial(bag_dir, bag_name, trial_csv, goal_xy, pose_node,
                                                traj_name, follow_args, route, relax=relax)
                    finally:
                        if "dist" in relax_state:
                            for p, v in relax_params.items():
                                try:
                                    set_controller_param(pose_node, f"{heading_tol_set}.{p}", float(v),
                                                         server="planner_server")
                                except Exception as e:
                                    log(f"WARNING: could not restore {heading_tol_set}.{p} ({e}) -- "
                                        f"the next trials may run without the heading rule")
                            log(f"{traj_name}: arrival heading rule restored")
                else:
                    # train_from_scratch: the last bootstrap trial and the first NN trials
                    # (EARLY_GOAL_TRIALS in all) aim at goals further from walls and craters;
                    # the first, still poor, models drove into the walls (11/30, 12/02)
                    early_clr = None
                    if (fs_cfg is not None and args.early_goal_clearance > 0
                            and fs_cfg["n_bootstrap"] <= i < fs_cfg["n_bootstrap"] + EARLY_GOAL_TRIALS):
                        early_clr = args.early_goal_clearance
                        log(f"{traj_name}: early NN trial -- GP goals >= {early_clr:g} m from "
                            f"walls and craters")
                    novelty = None
                    if args.waypoint_mode == "gp_novel":
                        novelty = dict(weight=args.gp_novelty_weight, model=controller_model(),
                                       history=parsed["nn_history_steps"], terrain=novelty_terrain,
                                       fmean=parsed["fmean"], fstd=parsed["fstd"])
                    if not run_gp_explorer(gp_explorer_path, bag_dir, traj_name, early_clr,
                                           args.gp_max_path_length, novelty):
                        sys.exit(f"FATAL: gp_explorer_gpu.py failed {GP_EXPLORER_MAX_ATTEMPTS} "
                                 f"times for {traj_name} -- aborting entire run")
                    goal_xy = read_goal_xy(pose_csv)
                    outcome = run_one_trial(bag_dir, bag_name, pose_csv, goal_xy, pose_node,
                                            traj_name)
                if outcome != "no_movement":
                    break
                log(f"trial {i}/{args.n_trajectories} ({traj_name}): no movement detected "
                    f"(attempt {attempt}/{NO_MOVEMENT_MAX_ATTEMPTS}) -- discarding {bag_path} "
                    f"and re-planning this trial")
                shutil.rmtree(bag_path, ignore_errors=True)
            else:
                log(f"trial {i}/{args.n_trajectories} ({traj_name}): no movement detected "
                    f"{NO_MOVEMENT_MAX_ATTEMPTS} times in a row -- giving up on this trial, "
                    f"treating as a normal stall")
                outcome = "stalled"
            if args.waypoint_mode == "dyn" and not bag_path.exists():
                log(f"trial {i}/{args.n_trajectories}: no dynamics trajectory driven -- skipped")
                continue

            trapped = outcome == "recovery_failed"
            if trapped:
                outcome = "stalled"   # for trial_outcomes.csv / dynamics_retrain: a failed trial
            record_outcome(bag_dir, bag_name, outcome, goal_xy)
            if relax_params:
                path = bag_dir / "heading_relax.csv"
                new = not path.exists()
                with open(path, "a") as f:
                    if new:
                        f.write("bag,relaxed,t_relax_s,dist_at_relax_m,relax_after_s,outcome\n")
                    rel = "dist" in relax_state
                    f.write(f"{bag_name},{int(rel)},{relax_state['t'] if rel else float('nan'):.1f},"
                            f"{relax_state['dist'] if rel else float('nan'):.3f},"
                            f"{args.lawnmower_relax_after:g},{outcome}\n")
            if outcome != "safety_stop":
                check_finished_bag(pose_node, bag_dir, bag_name, args.bag_check)
            run_gp_uncertainty(gp_uncertainty_path, bag_dir, bag_name)
            if tm_cfg is not None:
                deploy_terrain_map(pose_node, tm_cfg, bag_dir, bag_name)
            if edge_eval is not None and outcome != "safety_stop" and i < args.n_trajectories:
                check_edge_lane(bag_dir, bag_name, i, edge_eval, edge_returns)
            if fs_cfg is not None:
                record_deployed_model(bag_dir, bag_name, fs_cfg)
            if outcome == "reached":
                n_success += 1
                log(f"trial {i}/{args.n_trajectories} ({traj_name}): waypoint reached")
            elif outcome == "safety_stop":
                sys.exit(f"FATAL: safety_watchdog triggered an emergency stop during "
                         f"trial {i}/{args.n_trajectories} ({traj_name}) -- aborting entire "
                         f"run. Check the waypoint.launch.py log for the safety_watchdog "
                         f"diagnostic message.")
            else:
                log(f"trial {i}/{args.n_trajectories} ({traj_name}): FAILED to reach "
                    f"waypoint (stalled) -- planning a new trajectory")
            # gp_dyn: the dynamics trajectories after the gp trial, in their own bag; the
            # retraining below then has both (a trapped rover skips them)
            if args.waypoint_mode == "gp_dyn" and not trapped and args.dyn_ratio > 0:
                explorer.set_model(dyn_model())
                dyn_name = f"dyn_{i:02d}"
                p0 = pose_node.pose()
                if run_dyn_block(explorer, pose_node, bag_dir, dyn_name, args.dyn_ratio):
                    record_outcome(bag_dir, dyn_name, "reached",
                                   (p0[0], p0[1]) if p0 is not None else (math.nan, math.nan))
                    if fs_cfg is not None:
                        record_deployed_model(bag_dir, dyn_name, fs_cfg)
                    check_finished_bag(pose_node, bag_dir, dyn_name, args.bag_check)
            maybe_retrain(pose_node, retrain_cfg, bag_dir, bag_dir / bag_name)
            if fs_cfg is not None and i >= fs_cfg["n_bootstrap"]:
                if fs_cfg["async"] and i > fs_cfg["async_serial_trials"]:
                    finish_background_from_scratch(pose_node, fs_cfg, pending)
                    pending = start_background_from_scratch(fs_cfg, bag_dir, bag_dir / bag_name,
                                                            f"trial{i:02d}")
                else:
                    maybe_train_from_scratch(pose_node, fs_cfg, bag_dir, bag_dir / bag_name,
                                              f"trial{i:02d}")
            if trapped and i < args.n_trajectories:
                wait_for_resume(pose_node, bag_dir, i)

        # the last trial's iteration: wait for it so the run ends with its checkpoint saved
        finish_background_from_scratch(pose_node, fs_cfg, pending)
        pending = None

        if start_i > 1:
            log(f"all trials complete: reached the {args.n_trajectories}-trial target "
                f"(ran {n_run} new trial(s) this session, {n_success}/{n_run} successful; "
                f"{start_i - 1} already existed from before)")
        else:
            log(f"all {args.n_trajectories} trials complete: "
                f"{n_success}/{args.n_trajectories} successful")
    finally:
        abort_background_from_scratch(pending)
        for pname in (planner_tols if heading_tol_set is not None else ()):
            off = planner_restore[pname]
            try:
                set_controller_param(pose_node, f"{heading_tol_set}.{pname}", off,
                                     server="planner_server")
                log(f"{heading_tol_set}: {pname} back to {str(off).lower() if isinstance(off, bool) else f'{off:g}'}")
            except Exception as e:
                log(f"WARNING: could not reset {heading_tol_set}.{pname} ({e}) -- "
                    f"restart the launch before other runs")
        pose_node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
