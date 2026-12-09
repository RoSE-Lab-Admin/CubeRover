"""Get the rover unstuck when its footprint is in or against an obstacle.

The planner (smac GridBasedCustom) and the MPPI controller both give up when
the rover's centre is in INSCRIBED/LETHAL cost or its footprint touches a
LETHAL cell (StartOccupied / "Optimizer fail to compute path"), and Nav2's own
BackUp/DriveOnHeading refuse to move a footprint that is already in collision.
This helper detects exactly that condition and drives the rover out:

  1. stuck check: the planner's rule, on the global costmap at the mocap pose
  2. pick an escape motion: forward/backward x straight/arc-left/arc-right.
     The arcs are driven at full lock (SPEED, WZ_LOCK = MPPI's limits): the
     real rover then turns on a ~1.2 m radius (12/02: 11/30 kinematics bags,
     actual yaw rate 0.22x the commanded at 0.2 m/s, quartiles 0.17-0.29; at
     0.15 m/s only 0.10x); the arc shape is simulated from rest through the
     base controller's rate limiter (_arc_profile) and must stay valid for
     YAW_GAIN_RANGE. Judged on a FINE_RES copy of the global
     costmap (that has the map's 0.2 m cells: next to a wall every 2 cm of
     motion flipped the rover between stuck and free). A candidate is valid if its swept footprint never
     reaches an obstacle other than the one(s) it already touches, never
     gets deeper into them (PLAN_DEPTH_TOL), and becomes un-stuck within
     MAX_DIST. Past that free point it backs off further (11/30): on along the
     same motion until the footprint is RETREAT_CLEARANCE from every obstacle,
     staying free, at most RETREAT_MAX_DIST in total. The valid one that gets
     the most clearance (up to RETREAT_CLEARANCE) wins, ties -> the shorter
     drive -- at a wall that is the arc turning away from it. No valid
     candidate -> no escape.
  3. drive it at SPEED, open loop (no controller, no dynamics model), until
     the rover is free AND RETREAT_CLEARANCE clear (or at the candidate's
     back-off distance), or on RETREAT_MAX_DIST / TIMEOUT / a new obstacle
     ahead. Before 11/30 it stopped as soon as the planner could plan again
     (0.05-0.4 m): with the first from-scratch NN models (11/30, trials 6-8)
     MPPI put the rover back into the wall 2-4 s later, every time. The
     planner is still asked every STEP; that only goes into the log.

The caller supplies a node that is NOT in a persistent executor (this spins
it; see CLAUDE.md) and a get_pose() -> (x, y, yaw) or None, kept current by
something else (or by spinning that same node).
"""
import math
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from rclpy.action import ActionClient
from scipy.ndimage import distance_transform_edt, label

LETHAL = 254
INSCRIBED = 253
FOOTPRINT_HALF_L = 0.37     # m, nav2_param2.yaml footprint [[0.37, 0.23], ...]
FOOTPRINT_HALF_W = 0.23
SPEED = 0.20                # m/s (MPPI vx_max; slower turns even less, see above)
WZ_LOCK = 0.63              # rad/s commanded on the arcs (MPPI wz_max)
ARC_RADIUS = 1.2            # m, the real radius of a full-lock arc at SPEED (steady state)
# The arcs start from rest through the Pi base controller's rate limiter, which reaches full
# speed in 0.4 s but full lock only after 3 s (12/02 bench: a forward-left arc off the north
# wall went ~straight into it for the first 0.1 m). So an arc is simulated: commands ramped at
# RAMP_AX / RAMP_AZ, actual yaw rate = YAW_GAIN x the applied wz (11/30 bags: 0.22, quartiles
# 0.17-0.29 = YAW_GAIN_RANGE, an arc must be valid for the whole range).
RAMP_AX = 0.5               # m/s^2, Pi linear.x.max_acceleration (nav2_param2.yaml rate_limiter_ax)
RAMP_AZ = 0.4               # rad/s^2, Pi angular.z.max_acceleration (rate_limiter_az); 0.2117 before
                            # 12/09 (raised: turns start ~2x sooner, same current, no faults)
YAW_GAIN = 0.22
YAW_GAIN_RANGE = (0.17, 0.29)
FINE_RES = 0.05             # m, geometry is judged on a copy of the costmap at least this fine
INSCRIBED_RADIUS = FOOTPRINT_HALF_W   # m, centre closer than this to a wall = stuck (fine copy)
MAX_DIST = 1.0              # m: a candidate must be free within this
RETREAT_CLEARANCE = 0.5     # m: after getting free, back off until the footprint is this far from any obstacle
RETREAT_MAX_DIST = 1.0      # m driven at most in total (getting free + backing off)
MAX_TURN = math.radians(90.0)   # stop when the heading has changed this much
STEP = 0.05                 # m driven between "can Nav2 plan?" checks
TIMEOUT = 20.0              # s
SWEEP_DS = 0.02             # m, candidate sweep resolution
# "Driving further in" = the footprint's deepest point getting deeper into the obstacle than
# it is now (depth: m from that point to the nearest free cell, on a DEPTH_RES copy). Until
# 12/02 it counted footprint samples on LETHAL (+2 allowed): lying along a straight wall, 1-2
# deg of yaw put a whole new row of samples in and every motion stopped after 1-12 cm (bag 35).
DEPTH_RES = 0.01            # m
# (bag 35: turning away from a wall along the left side swings the rear-left corner ~3 cm deeper first)
PLAN_DEPTH_TOL = 0.04       # m deeper a candidate may get (choosing)
NEAR_OBSTACLE = 0.15        # m: obstacles this close to the footprint count as already touched
                            # (bag 35 bench: 5 cm from the wall, every motion grazing it was rejected)
DRIVE_DEPTH_TOL = 0.06      # m deeper the rover may get before the drive stops (pose noise, model)
# Before driving: send zero until the base controller's applied command has settled (bag 35:
# MPPI's last command was reverse + left, the rate limiter still applied +0.53 rad/s when the
# escape started and the "forward arc right" first turned left; the arcs are simulated from rest)
SETTLE_TIMEOUT = 4.0        # s (full lock -> 0 takes 1.6 s at RAMP_AZ, 3 s before 12/09)
SETTLE_VX, SETTLE_WZ = 0.02, 0.03   # m/s, rad/s: applied command counts as stopped below these
SETTLE_HOLD = 0.3           # s it must stay below them (messages received after the zero started)
# recovery.py drive-out: a motion must end at least this clear of every obstacle (bag 35: the
# only valid one slid along the north wall, 0.05 m clear, into the closed NE pocket)
DRIVE_OUT_MIN_CLEARANCE = 0.2   # m
CANDIDATES = [(g, k, f'{"forward" if g > 0 else "backward"} {name}')
              for g in (1, -1)
              for k, name in ((0.0, 'straight'), (1.0 / ARC_RADIUS, 'arc left'),
                              (-1.0 / ARC_RADIUS, 'arc right'))]

_PROFILES = {}


def _arc_profile(gear, turn, gain):
    """Robot-frame (s, x, y, yaw) arrays of a full-lock arc from rest: v and wz
    ramped by the base controller's rate limiter, yaw rate = gain x applied wz."""
    key = (gear, turn, gain)
    if key not in _PROFILES:
        dt, v, w, x, y, yaw, s = 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        w_cmd = math.copysign(WZ_LOCK, gear * turn)
        S, X, Y, A = [0.0], [0.0], [0.0], [0.0]
        while s < 3.0:
            v = min(SPEED, v + RAMP_AX * dt)
            w = max(-WZ_LOCK, min(WZ_LOCK, w + math.copysign(RAMP_AZ * dt, w_cmd)))
            x += gear * v * math.cos(yaw) * dt
            y += gear * v * math.sin(yaw) * dt
            yaw += gain * w * dt
            s += v * dt
            S.append(s), X.append(x), Y.append(y), A.append(yaw)
        _PROFILES[key] = tuple(np.array(a) for a in (S, X, Y, A))
    return _PROFILES[key]


def default_planner_id():
    """The planner navigation uses: planner_plugins[0] of the installed nav2
    yaml (same rule as nav2.launch.py)."""
    import yaml
    from ament_index_python.packages import get_package_share_directory
    path = f"{get_package_share_directory('nav2_stack')}/config/nav2_param2.yaml"
    with open(path) as f:
        return yaml.safe_load(f)['planner_server']['ros__parameters']['planner_plugins'][0]


class Escaper:
    def __init__(self, node, get_pose, planner_id, frame='world', robot_frame='rover_centre',
                 cmd_pub=None):
        self.node = node
        self.get_pose = get_pose
        self.planner_id = planner_id
        self.frame = frame
        self.robot_frame = robot_frame
        self.cmd_pub = cmd_pub or node.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.costmap_cli = node.create_client(GetCostmap, '/global_costmap/get_costmap')
        self.plan_ac = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
        self.grid = None
        self.log = node.get_logger()
        self.applied = None   # (vx, wz) the base controller applies (cmd_vel_out), see _settle
        node.create_subscription(TwistStamped, '/roseybot_base_controller/cmd_vel_out',
                                 self._applied_cb, 10)

    def _applied_cb(self, msg):
        self.applied = (msg.twist.linear.x, msg.twist.angular.z, time.monotonic())

    def _settle(self):
        """Send zero until the applied command (cmd_vel_out) is ~0 or SETTLE_TIMEOUT.
        Returns the applied (vx, wz) at the start, or None if cmd_vel_out is silent."""
        t0 = time.monotonic()
        peak = None          # largest applied command seen (log)
        still_since = None
        while time.monotonic() - t0 < SETTLE_TIMEOUT:
            self._cmd(0.0, 0.0)
            rclpy.spin_once(self.node, timeout_sec=0.05)
            a = self.applied
            if a is None or a[2] < t0:     # nothing received since the zero started
                if time.monotonic() - t0 > 0.5:
                    return peak            # cmd_vel_out silent: nothing to wait for
                continue
            if peak is None or abs(a[0]) + abs(a[1]) > abs(peak[0]) + abs(peak[1]):
                peak = a[:2]
            if abs(a[0]) < SETTLE_VX and abs(a[1]) < SETTLE_WZ:
                still_since = still_since or a[2]
                if a[2] - still_since >= SETTLE_HOLD:
                    break
            else:
                still_since = None
        return peak

    # ── costmap ──────────────────────────────────────────────────────────────
    def _load_costmap(self, timeout=10.0):
        if self.grid is not None:
            return True
        if not self.costmap_cli.wait_for_service(timeout_sec=timeout):
            self.log.warn('escape: /global_costmap/get_costmap unavailable')
            return False
        fut = self.costmap_cli.call_async(GetCostmap.Request())
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        if not fut.done() or fut.result() is None:
            self.log.warn('escape: get_costmap timed out')
            return False
        m = fut.result().map
        md = m.metadata
        self.res = md.resolution
        self.ox, self.oy = md.origin.position.x, md.origin.position.y
        grid = np.array(m.data, dtype=np.uint8).reshape(md.size_y, md.size_x)
        self._build(grid)
        return True

    def _build(self, grid):
        """Fine copies of the costmap grid (self.res / ox / oy = the costmap's)."""
        # depth into an obstacle: m from a LETHAL point to the nearest free cell
        fd = max(1, int(round(self.res / DEPTH_RES)))
        self.depth_res = self.res / fd
        self.depth = distance_transform_edt(np.kron(grid == LETHAL, np.ones((fd, fd), dtype=bool))
                                            ).astype(np.float32) * self.depth_res
        f = max(1, int(round(self.res / FINE_RES)))
        lethal = np.kron(grid == LETHAL, np.ones((f, f), dtype=bool))
        self.res /= f
        dist, idx = distance_transform_edt(~lethal, return_indices=True)
        self.lethal_dist = dist * self.res  # m to nearest lethal cell
        # fine copy: LETHAL as in the costmap, INSCRIBED recomputed at the fine resolution
        self.grid = np.where(lethal, LETHAL,
                             np.where(self.lethal_dist <= INSCRIBED_RADIUS, INSCRIBED, 0)).astype(np.uint8)
        self.labels, _ = label(lethal)
        self.near_label = self.labels[idx[0], idx[1]]   # label of the nearest lethal cell
        # footprint sample points (robot frame): outline + interior at ~half a cell
        step = self.res / 2.0
        xs = np.arange(-FOOTPRINT_HALF_L, FOOTPRINT_HALF_L + 1e-9, step)
        ys = np.arange(-FOOTPRINT_HALF_W, FOOTPRINT_HALF_W + 1e-9, step)
        gx, gy = np.meshgrid(xs, ys)
        self.fp_area = np.stack([gx.ravel(), gy.ravel()], 1)
        edge = ((np.isclose(np.abs(gx), xs.max()) | np.isclose(np.abs(gy), ys.max()))).ravel()
        self.fp_edge = self.fp_area[edge]
        return True

    def _cells(self, x, y, yaw, pts):
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * pts[:, 0] - s * pts[:, 1]
        wy = y + s * pts[:, 0] + c * pts[:, 1]
        i = np.floor((wx - self.ox) / self.res).astype(int)
        j = np.floor((wy - self.oy) / self.res).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < self.grid.shape[1]) & (j < self.grid.shape[0])
        return i.clip(0, self.grid.shape[1] - 1), j.clip(0, self.grid.shape[0] - 1), inside

    def is_stuck(self, pose):
        """The planner's start check (smac collision_checker): centre cost
        INSCRIBED/LETHAL, or a footprint-edge cell LETHAL (or off the map)."""
        x, y, yaw = pose
        i, j, inside = self._cells(x, y, yaw, np.zeros((1, 2)))
        if not inside[0] or self.grid[j[0], i[0]] >= INSCRIBED:
            return True
        i, j, inside = self._cells(x, y, yaw, self.fp_edge)
        return bool((~inside).any() or (self.grid[j, i] == LETHAL).any())

    def _overlap(self, pose):
        """(depth: m the footprint reaches into LETHAL, 1.0 if off the map; set of
        obstacle labels touched)."""
        i, j, inside = self._cells(*pose, self.fp_area)
        on = inside & (self.grid[j, i] == LETHAL)
        if not inside.all():
            depth = 1.0
        else:
            x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            pts = self.fp_area
            di = np.floor((x + c * pts[:, 0] - s * pts[:, 1] - self.ox) / self.depth_res).astype(int)
            dj = np.floor((y + s * pts[:, 0] + c * pts[:, 1] - self.oy) / self.depth_res).astype(int)
            d = self.depth[dj.clip(0, self.depth.shape[0] - 1), di.clip(0, self.depth.shape[1] - 1)]
            depth = float(d.max())
        return depth, set(np.unique(self.labels[j[on], i[on]]).tolist())

    def _start_overlap(self, pose):
        """_overlap(pose), plus the obstacles within NEAR_OBSTACLE of the footprint
        among the labels: the ones the rover is against may be grazed (depth limited)."""
        d0, labels0 = self._overlap(pose)
        i, j, inside = self._cells(*pose, self.fp_area)
        near = inside & (self.lethal_dist[j, i] <= NEAR_OBSTACLE)
        return d0, labels0 | set(np.unique(self.near_label[j[near], i[near]]).tolist())

    def _clearance(self, pose):
        i, j, inside = self._cells(*pose, self.fp_area)
        return float(self.lethal_dist[j, i].min()) if inside.all() else 0.0

    @staticmethod
    def _along(pose, gear, k, s, gain=YAW_GAIN):
        """Pose after driving s (m) of a candidate from pose: straight (k = 0), or
        a full-lock arc to the side of k, simulated from rest (_arc_profile)."""
        x, y, yaw = pose
        if abs(k) < 1e-9:
            s = gear * s
            return x + s * math.cos(yaw), y + s * math.sin(yaw), yaw
        S, X, Y, A = _arc_profile(gear, 1 if k > 0 else -1, gain)
        px, py, pa = (float(np.interp(s, S, v)) for v in (X, Y, A))
        c, si = math.cos(yaw), math.sin(yaw)
        return x + c * px - si * py, y + si * px + c * py, yaw + pa

    def _sweep_ok(self, pose, gear, k, s_end, d0, labels0, gain=YAW_GAIN):
        """True if driving the candidate to s_end never touches a new obstacle or
        gets deeper into the current one(s) than PLAN_DEPTH_TOL more than now."""
        s = SWEEP_DS
        while s <= s_end + 1e-9:
            d, labels = self._overlap(self._along(pose, gear, k, s, gain))
            if labels - labels0 or d > d0 + PLAN_DEPTH_TOL:
                return False
            s += SWEEP_DS
        return True

    def _retreat(self, pose, gear, k, s_free, d0, labels0, max_dist=RETREAT_MAX_DIST):
        """Back-off past the free point: on along the candidate until the
        footprint is RETREAT_CLEARANCE from every obstacle, as long as it stays
        free and touches nothing new, at most RETREAT_MAX_DIST in total.
        Returns (distance, clearance there); if it never gets that clear, the
        point with the most clearance. This is also what prefers turning away
        from a wall over sliding along it."""
        best_s = s_free
        best_c = self._clearance(self._along(pose, gear, k, s_free))
        s = s_free
        while best_c < RETREAT_CLEARANCE and s + SWEEP_DS <= max_dist + 1e-9:
            s += SWEEP_DS
            p = self._along(pose, gear, k, s)
            d, labels = self._overlap(p)
            if labels - labels0 or d > d0 + PLAN_DEPTH_TOL:
                break
            # it may pass a point the stuck rule flags again (the live global costmap
            # has the map's 0.2 m cells: next to a wall the rover flips between stuck and
            # free every few cm, 12/02) -- it only must not drive further in; the back-off
            # ends at a free point
            if self.is_stuck(p):
                continue
            c = self._clearance(p)
            if c > best_c + 1e-9:
                best_s, best_c = s, c
        return best_s, best_c

    def choose(self, pose, max_dist=RETREAT_MAX_DIST, min_clear=0.0):
        """Evaluate the escape candidates. Returns (best or None, all results);
        a result is dict(name, gear, k, valid, dist (free point), retreat
        (back-off end), clearance (there), reason). min_clear: a candidate must
        end at least this clear (recovery.py's drive-out)."""
        d0, labels0 = self._start_overlap(pose)
        # free within MAX_DIST, or the drive-out's longer max_dist (bag 35: reversing with
        # the rear swinging away from the north wall was free only after 1.02 m)
        free_within = max(MAX_DIST, max_dist)
        results = []
        for gear, k, name in CANDIDATES:
            r = dict(name=name, gear=gear, k=k, valid=False, dist=None, retreat=None,
                     clearance=None, reason='')
            s = SWEEP_DS
            while s <= free_within + 1e-9:
                p = self._along(pose, gear, k, s)
                d, labels = self._overlap(p)
                if labels - labels0:
                    r['reason'] = f'reaches a different obstacle at {s:.2f} m'
                    break
                if d > d0 + PLAN_DEPTH_TOL:
                    r['reason'] = f'drives further into the obstacle at {s:.2f} m'
                    break
                if not self.is_stuck(p):
                    s_ret, clr = self._retreat(pose, gear, k, s, d0, labels0, max_dist)
                    # the real turn rate varies: the arc must be safe for the whole range
                    bad = [g for g in YAW_GAIN_RANGE if k != 0.0 and not self._sweep_ok(
                        pose, gear, k, s_ret, d0, labels0, g)]
                    if bad:
                        r['reason'] = f'touches an obstacle if it turns {bad[0]:.2f}x the command'
                    elif clr < min_clear:
                        r['reason'] = (f'only {clr:.2f} m clear at {s_ret:.2f} m '
                                       f'(needs {min_clear:.2f})')
                    else:
                        r.update(valid=True, dist=s, retreat=s_ret, clearance=clr)
                    break
                s += SWEEP_DS
            else:
                r['reason'] = f'still stuck after {free_within:.1f} m'
            results.append(r)
        valid = [r for r in results if r['valid']]
        if not valid:
            return None, results
        # most clearance up to RETREAT_CLEARANCE; ties (within 2 cm) -> shorter drive, then straight
        best = max(valid, key=lambda r: (round(min(r['clearance'], RETREAT_CLEARANCE) / 0.02),
                                         -r['retreat'], r['k'] == 0.0))
        return best, results

    # ── driving ──────────────────────────────────────────────────────────────
    def _cmd(self, vx, wz):
        m = TwistStamped()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = self.robot_frame
        m.twist.linear.x, m.twist.angular.z = float(vx), float(wz)
        self.cmd_pub.publish(m)

    def _plan_goal(self, goal_xy):
        g = ComputePathToPose.Goal()
        g.goal = PoseStamped()
        g.goal.header.frame_id = self.frame
        g.goal.header.stamp = self.node.get_clock().now().to_msg()
        g.goal.pose.position.x, g.goal.pose.position.y = float(goal_xy[0]), float(goal_xy[1])
        g.goal.pose.orientation.w = 1.0
        g.planner_id = self.planner_id
        g.use_start = False  # from the robot's current pose, like the BT
        return g

    def run(self, goal_xy, force=False, max_dist=RETREAT_MAX_DIST, plan_goal=None):
        """Escape if stuck. Returns (escaped, message). escaped=False with a
        message when not stuck, no valid motion, or the drive gave up.
        force=True (recovery.py): drive out even though this check says the rover
        is not stuck -- the planner can still have no path from there (right at a
        wall, 12/02); every candidate is then free at once and only the back-off
        is driven. plan_goal (a PoseStamped, recovery.py): only succeed once the
        footprint is RETREAT_CLEARANCE clear AND the planner can plan to it; keep
        going until then, up to max_dist / MAX_TURN."""
        if not self._load_costmap():
            return False, 'no costmap'
        pose = self.get_pose()
        if pose is None:
            return False, 'no pose'
        if not force and not self.is_stuck(pose):
            return False, 'not stuck'
        # stop first: the arcs are simulated from rest (bag 35)
        t_settle = time.monotonic()
        applied0 = self._settle()
        if applied0 is not None and (abs(applied0[0]) >= SETTLE_VX or abs(applied0[1]) >= SETTLE_WZ):
            self.log.info(f'escape: waited {time.monotonic() - t_settle:.1f} s for the applied command '
                          f'({applied0[0]:.2f} m/s, {applied0[1]:.2f} rad/s) to settle')
        pose = self.get_pose() or pose
        best, results = self.choose(pose, max_dist,
                                    DRIVE_OUT_MIN_CLEARANCE if plan_goal is not None else 0.0)
        summary = '; '.join(
            f"{r['name']}: " + (f"free after {r['dist']:.2f} m, {r['clearance']:.2f} m clear "
                                f"at {r['retreat']:.2f} m" if r['valid'] else r['reason'])
            for r in results)
        if best is None:
            self.log.warn(f'escape: stuck at ({pose[0]:.2f}, {pose[1]:.2f}) but no safe way out '
                          f'-- not escaping. [{summary}]')
            return False, 'no valid escape motion'
        self.log.warn(f"escape: stuck at ({pose[0]:.2f}, {pose[1]:.2f}), driving {best['name']} "
                      f"(free after ~{best['dist']:.2f} m, backing off to ~{best['retreat']:.2f} m, "
                      f"{best['clearance']:.2f} m clear). [{summary}]")
        planner_up = self.plan_ac.wait_for_server(timeout_sec=5.0)

        vx = SPEED * best['gear']
        # full lock on the arcs: the commanded radius (0.32 m) is far tighter than the
        # rover turns (~1.2 m, see the module docstring)
        wz = math.copysign(WZ_LOCK, vx * best['k']) if best['k'] != 0.0 else 0.0
        d0, labels0 = self._start_overlap(pose)
        last = pose
        driven, next_check = 0.0, STEP
        t0 = time.monotonic()
        plan_fut = result_fut = None
        plan_ok = False     # latest planner answer from a free pose
        plan_ok_at = None   # m driven when the planner first could plan again (log)
        best_clear = 0.0
        outcome = None
        while outcome is None:
            self._cmd(vx, wz)
            rclpy.spin_once(self.node, timeout_sec=0.05)
            p = self.get_pose()
            free = p is not None and not self.is_stuck(p)
            clear = self._clearance(p) if p is not None else 0.0
            if p is not None:
                driven += math.hypot(p[0] - last[0], p[1] - last[1])
                last = p
                d, labels = self._overlap(p)
                if labels - labels0 or d > d0 + DRIVE_DEPTH_TOL:
                    outcome = (free, f'stopped after {driven:.2f} m: would touch another obstacle / '
                                     f'drive further in ({d:.2f} m deep, was {d0:.2f})'
                               + (' (free)' if free else ''))
                    break
                if free and clear < best_clear - 0.15:
                    outcome = (True, f'stopped after {driven:.2f} m: getting closer to the wall again '
                                     f'({clear:.2f} m clear, was {best_clear:.2f})')
                    break
                best_clear = max(best_clear, clear if free else 0.0)
                turned = abs(math.atan2(math.sin(p[2] - pose[2]), math.cos(p[2] - pose[2])))
                if turned > MAX_TURN:
                    outcome = (free, f'stopped after {driven:.2f} m: turned {math.degrees(turned):.0f} deg')
                    break
            # ask the planner whether Nav2 can take over (needed with plan_goal, else log only)
            if planner_up:
                if plan_fut is None and result_fut is None and driven >= next_check:
                    next_check = driven + STEP
                    g = self._plan_goal(goal_xy)
                    if plan_goal is not None:
                        g.goal.pose = plan_goal.pose
                    plan_fut = self.plan_ac.send_goal_async(g)
                if plan_fut is not None and plan_fut.done():
                    handle = plan_fut.result()
                    plan_fut = None
                    if handle is not None and handle.accepted:
                        result_fut = handle.get_result_async()
                if result_fut is not None and result_fut.done():
                    res = result_fut.result()
                    result_fut = None
                    plan_ok = bool(res is not None and res.status == GoalStatus.STATUS_SUCCEEDED
                                   and res.result.path.poses and free)
                    if plan_ok and plan_ok_at is None:
                        plan_ok_at = driven
            if plan_goal is not None:
                # recovery: RETREAT_CLEARANCE clear AND the planner can plan to the goal
                if free and clear >= RETREAT_CLEARANCE and plan_ok:
                    outcome = (True, f'free, {clear:.2f} m clear and plannable after {driven:.2f} m')
            # escape: free AND backed off -- RETREAT_CLEARANCE clear, or at the candidate's back-off end
            elif free and (driven >= best['retreat'] - 1e-3 or clear >= RETREAT_CLEARANCE):
                outcome = (True, f'free and {clear:.2f} m clear after {driven:.2f} m')
            if outcome is not None:
                break
            if driven >= max_dist:
                outcome = (free, f'{"free" if free else "gave up"} after {driven:.2f} m '
                                 f'({clear:.2f} m clear)')
            elif time.monotonic() - t0 > TIMEOUT:
                outcome = (free, f'{"free" if free else "gave up"} after {TIMEOUT:.0f} s '
                                 f'({driven:.2f} m)')
        for _ in range(3):
            self._cmd(0.0, 0.0)
            rclpy.spin_once(self.node, timeout_sec=0.05)
        msg = outcome[1] + (f'; Nav2 could plan again after {plan_ok_at:.2f} m'
                            if plan_ok_at is not None else '')
        self.log.warn(f"escape ({best['name']}): {msg}")
        return outcome[0], msg
