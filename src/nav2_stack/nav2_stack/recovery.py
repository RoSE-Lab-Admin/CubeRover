"""Drive the rover out of a spot the planner cannot plan from (12/02).

The escape (escape.py) only acts when the rover is geometrically stuck. Close to
a wall the rover can be NOT stuck that way and still have no plan out: on 12/02
(lawnmower, early NN model) it lay along the north wall at (0.61, 2.73), and
GridBasedCustom answered "no valid path found" to every request (momentum zone /
cusp tail / R 1.5 m, on the global costmap's 0.2 m cells), Nav2's BackUp failed
too, and autonomous_trials retried the trial 3x from the same spot.

This helper, used by path_follower after a goal FAILED (and the escape did not
apply), does what one would do with the joystick:

  1. confirm: GridBasedCustom cannot plan from the current pose to the goal,
     CONFIRM_TRIES times in a row. If it can, there is nothing to recover from.
  2. drive out open loop on the escape's motions (escape.py: straight or a
     full-lock arc, 0.2 m/s / 0.63 rad/s = a real ~1.2 m radius, the one that
     gets clear of the wall soonest, simulated from rest through the Pi's rate
     limiter for real turn rates 0.17-0.29x the command, on a
     0.05 m copy of the costmap), until the footprint is 0.5 m clear AND
     GridBasedCustom can plan to the goal. At most DRIVE_OUT_MAX_DIST or 90 deg
     of heading change; it stops at once if it would get closer to the wall.
     Only motions that end >= DRIVE_OUT_MIN_CLEARANCE (escape.py) clear count;
     it first waits for the base controller's applied command to settle.

(A first version, 12/02, drove to a safe point with stock GridBased and a
kinematics MPPI instead; at the real trap both planners had no path from the
start pose on the 0.2 m cells, so it never moved.)

The caller supplies a node that is NOT in a persistent executor (the Escaper's
node; this spins it, see CLAUDE.md) and the Escaper.
"""
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient

CONFIRM_TRIES = 2
DRIVE_OUT_MAX_DIST = 2.0    # m per attempt (12/02 bag 35: the way out was a 1.7 m reverse arc)
DRIVE_OUT_ATTEMPTS = 2      # before giving up (-> autonomous_trials pauses the run)
PLAN_TIMEOUT_S = 8.0        # s for one planning request (max_planning_time is 5 s)


class Recovery:
    def __init__(self, node, escaper, planner_id):
        self.node = node
        self.escaper = escaper
        self.planner_id = planner_id     # the navigation planner (GridBasedCustom)
        self.log = node.get_logger()
        # own action client with a timeout (BasicNavigator.getPath() waits forever)
        self.plan_ac = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')

    def can_plan(self, goal_pose):
        """GridBasedCustom finds a path from the current pose to goal_pose."""
        if not self.plan_ac.wait_for_server(timeout_sec=2.0):
            self.log.warn('recovery: compute_path_to_pose unavailable')
            return False
        g = ComputePathToPose.Goal()
        g.goal = PoseStamped()
        g.goal.header.frame_id = goal_pose.header.frame_id or 'world'
        g.goal.header.stamp = self.node.get_clock().now().to_msg()
        g.goal.pose = goal_pose.pose
        g.planner_id = self.planner_id
        g.use_start = False
        t0 = time.monotonic()
        fut = self.plan_ac.send_goal_async(g)
        while not fut.done() and time.monotonic() - t0 < PLAN_TIMEOUT_S:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        handle = fut.result() if fut.done() else None
        if handle is None or not handle.accepted:
            return False
        res_fut = handle.get_result_async()
        while not res_fut.done() and time.monotonic() - t0 < PLAN_TIMEOUT_S:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        res = res_fut.result() if res_fut.done() else None
        return bool(res is not None and res.status == GoalStatus.STATUS_SUCCEEDED
                    and res.result.path.poses)

    def confirm_no_path(self, goal_pose):
        """True if GridBasedCustom fails CONFIRM_TRIES times in a row from here."""
        for _ in range(CONFIRM_TRIES):
            if self.can_plan(goal_pose):
                return False
        return True

    def run(self, goal_pose):
        """Drive out. Returns (ok, message); the caller re-sends the goal on ok."""
        goal_xy = (goal_pose.pose.position.x, goal_pose.pose.position.y)
        msgs = []
        for attempt in range(1, DRIVE_OUT_ATTEMPTS + 1):
            # each attempt picks its motion afresh from where the last one ended
            # (12/02 bench: straight along the wall into a corner, then reversing would do)
            ok, msg = self.escaper.run(goal_xy, force=True, max_dist=DRIVE_OUT_MAX_DIST,
                                       plan_goal=goal_pose)
            if not ok or 'plannable' not in msg:
                # ended without "clear and plannable": fine if the planner can plan from here now
                ok = self.can_plan(goal_pose)
                msg += f"; {self.planner_id} {'can' if ok else 'still cannot'} plan to the goal from here"
            msgs.append(f'attempt {attempt}: {msg}')
            if ok:
                break
        msg = ' | '.join(msgs)
        pose = self.escaper.get_pose()
        if pose is not None:
            msg += f' (now at ({pose[0]:.2f}, {pose[1]:.2f}))'
        self.log.warn(f"recovery {'succeeded' if ok else 'FAILED'}: {msg}")
        return ok, msg
