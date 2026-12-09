"""Dynamics-exploration trajectories: hold one [vx, wz] command for HOLD_S seconds, chosen to
cover the dynamics model's input space, not the map (autonomous_trials waypoint_mode gp_dyn /
dyn). 12/04 offline replay (pool-based, plain MLP): mixing 2 of these per GP trial lowered the
held-out yaw-rate error ~25-35% at 8 min of data and ~17% at 20 min vs GP only.

One trajectory:
  1. stop: send zero until the base controller's applied command (cmd_vel_out) is ~0
     (escape.Escaper._settle), so the rollouts below can start from rest (and the NN's
     history is zeros, as assumed).
  2. candidates: CANDIDATE_VX x CANDIDATE_WZ without |vx| < min_vx (MPPI's deadband, so no
     turns on the spot either) and without turns tighter than min_radius (commanded |vx| / |wz|;
     66 with 0.08 m/s and 0.3 m). Each one's applied command sequence is simulated through the
     base controller's rate limiter (ramp up, hold HOLD_S, ramp back to 0) and rolled out from the
     current pose: kinematics, kinematics with the yaw rate x WIDE_YAW_GAIN (the real rover turns
     much less than commanded), straight (no turning at all: 12/06 test, slow commands turned at
     only 0.02-0.17x the command), and the current NN (the deployed from-scratch / terrain
     model, when there is one). A candidate is feasible only if the rover's footprint keeps
     >= MIN_CLEARANCE from every LETHAL cell of the global costmap in all of them.
     The NN rollout is the controller's (NNDynamics): plain MLP [vx, wz] history -> [corr_fwd,
     corr_yaw]; terrain model (terrain_nn MLP or terrain_gp slip GP) + [pitch, roll] -> [corr_fwd,
     lateral, corr_yaw], step 0 at the measured attitude (/rover/pose), steps 1.. at the
     attitude its own height map gives at the predicted pose (model.attitude()).
  3. selection among the feasible ones (select):
       cosine   -- lowest similarity to the data so far: for every 5-step input window of the
                   candidate (the NN's normalized [vx, wz] history, as dynamics_retrain builds
                   it) its highest cosine similarity to any window in bag_dir's bags, averaged.
                   terrain=True (terrain_nn / terrain_gp runs): every window also carries the
                   rover's [pitch, roll] / ATT_SCALE at that step -- measured in the bags, along
                   the terrain model's predicted path (its height map) for a candidate (the
                   measured attitude at the start while there is no terrain model yet) -- so a
                   command counts as new if it was not driven on such a slope yet
       distance -- highest mean Euclidean distance to the nearest window (same windows)
       random   -- uniform
  4. drive it open loop on /cmd_vel; cancelled (zero sent) as soon as the measured footprint
     clearance drops below ABORT_CLEARANCE, the pose goes stale, or safety_stop fires; then
     stop again (the ramp-down is recorded too).

The caller records the bag (one per block of trajectories) and passes the trajectory count.
Nothing here runs unless waypoint_mode is gp_dyn or dyn.
"""
import math
import random
import time
from pathlib import Path

import numpy as np
import rclpy

from nav2_stack.escape import RAMP_AX, RAMP_AZ

CANDIDATE_VX = np.round(np.arange(-0.20, 0.2001, 0.05), 3) + 0.0     # m/s (MPPI vx limits)
CANDIDATE_WZ = np.round(np.linspace(-0.63, 0.63, 15), 3)         # rad/s (MPPI wz_max)
HOLD_S = 5.0            # s each command is held (wz needs ~1.6 s to ramp to full lock, ~3 s before 12/09)
DT = 0.1                # s, cmd_vel_out / NN step
MIN_CLEARANCE = 0.5     # m from LETHAL, every rollout, the whole trajectory (start included)
ABORT_CLEARANCE = 0.4   # m: measured footprint clearance below this cancels the trajectory
WIDE_YAW_GAIN = 0.25    # x commanded yaw rate for the wide-turn kinematics rollout (escape.py:
                        # real 0.17-0.29x at 0.2 m/s)
MIN_VX = 0.08           # m/s: slowest |vx| (nav2_param2.yaml VelocityDeadbandCritic deadband_velocities[0]:
                        # MPPI avoids slower; 12/06 test: at 0.05 m/s the rover moved ~0.1 m in 5 s
                        # and barely turned)
MIN_CMD_RADIUS = 0.3    # m: tightest commanded turn |vx| / |wz| (= kinematics' radius; the real
                        # rover turns ~4x wider). No turns on the spot (vx = 0). MPPI's full lock at
                        # full speed is 0.2 / 0.63 = 0.32 m; it goes tighter in ~5 % of its turning
POSE_STALE_S = 0.5      # s without a new pose cancels the trajectory
CMD_PERIOD = 0.05       # s between /cmd_vel messages while driving
STAT_VX, STAT_WZ = 0.02, 0.02    # dynamics_retrain: a sample counts as commanded above these
HISTORY = 4             # past steps in the NN input (nav2_param2.yaml nn_history_steps)
ATT_SCALE = 0.1         # rad: pitch / roll in the terrain selection windows are divided by this
                        # (= dynamics_retrain.ATT_SCALE, what the terrain model divides them by)
POSE_TOPIC = "/rover/pose"   # base_link pose in the bags (attitude for terrain selection)
CMD_OUT_TOPIC = "/roseybot_base_controller/cmd_vel_out"
SELECT_MODES = ("cosine", "distance", "random")


def applied_profile(vx, wz, hold_s=HOLD_S):
    """(N, 2) applied [vx, wz] at DT from rest: ramped by the base controller's rate limiter
    toward (vx, wz), held until hold_s, then ramped back to 0."""
    cv = cw = t = 0.0
    out = []
    while t < hold_s - 1e-9 or abs(cv) > 1e-6 or abs(cw) > 1e-6:
        tv, tw = (vx, wz) if t < hold_s - 1e-9 else (0.0, 0.0)
        cv += float(np.clip(tv - cv, -RAMP_AX * DT, RAMP_AX * DT))
        cw += float(np.clip(tw - cw, -RAMP_AZ * DT, RAMP_AZ * DT))
        out.append((cv, cw))
        t += DT
    return np.array(out, dtype=np.float32)


def quat_to_pitch_roll(qx, qy, qz, qw):
    """ROS (ZYX) pitch and roll (dynamics_retrain._quat_to_pitch_roll, NNDynamics)."""
    pitch = np.arcsin(np.clip(2.0 * (qw * qy - qz * qx), -1.0, 1.0))
    roll = np.arctan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx ** 2 + qy ** 2))
    return pitch, roll


def windows(cmds, fmean, fstd, history=HISTORY, pad=True, att=None):
    """NN input windows (normalized [vx, wz] of steps k-history..k, oldest first) for every
    commanded step k of cmds (N, 2); pad: steps before the first are 0 (from rest).
    att (N, 2) [pitch, roll] per step: appended / ATT_SCALE (terrain selection)."""
    c = np.asarray(cmds, dtype=np.float32)
    a = None if att is None else np.asarray(att, np.float32).reshape(-1, 2)
    if pad:
        c = np.concatenate([np.zeros((history, 2), np.float32), c])
        if a is not None:
            a = np.concatenate([np.repeat(a[:1], history, 0), a])
    dim = 2 * (history + 1) + (0 if a is None else 2)
    if len(c) <= history:
        return np.zeros((0, dim), np.float32)
    cn = (c - fmean) / fstd
    idx = np.arange(history, len(c))
    idx = idx[(np.abs(c[idx, 0]) > STAT_VX) | (np.abs(c[idx, 1]) > STAT_WZ)]
    W = np.concatenate([cn[idx - history + j] for j in range(history + 1)], 1)
    if a is not None:
        W = np.concatenate([W, a[idx] / ATT_SCALE], 1)
    return W.astype(np.float32)


class DynamicsExplorer:
    def __init__(self, node, escaper, bag_dir: Path, fmean, fstd, select="cosine",
                 hold_s=HOLD_S, history=HISTORY, min_radius=MIN_CMD_RADIUS, min_vx=MIN_VX,
                 terrain=False, log=print):
        if select not in SELECT_MODES:
            raise ValueError(f"select must be one of {SELECT_MODES}")
        self.node = node              # PoseWatcher: pose(), pose_stamp, safety_stop, att
        self.esc = escaper            # costmap, footprint, _settle(), _cmd()
        self.bag_dir = Path(bag_dir)
        self.fmean = np.asarray(fmean, np.float32)
        self.fstd = np.asarray(fstd, np.float32)
        self.select = select
        self.hold_s = hold_s
        self.history = history
        self.log = log
        self.terrain = bool(terrain)  # selection windows with [pitch, roll]
        self.dim = 2 * (history + 1) + (2 if self.terrain else 0)
        self.cands = [(float(v), float(w)) for v in CANDIDATE_VX for w in CANDIDATE_WZ
                      if abs(v) >= min_vx - 1e-9 and abs(v) >= min_radius * abs(w) - 1e-9]
        self.profiles = [applied_profile(v, w, hold_s) for v, w in self.cands]
        self.cand_win = [windows(p, self.fmean, self.fstd, history) for p in self.profiles]
        self._bag_windows = {}        # bag path -> windows (finished bags only)
        self._extra = []              # windows of trajectories driven into a bag not read yet
        self._extra_bag = None        # ... that bag
        self.recording = None         # bag being recorded (set by the caller): never read
        self._typestore = None
        self.nn = None
        self.nn_path = None
        self.nn_terrain = False       # the loaded model takes [pitch, roll] (terrain_nn / terrain_gp)
        self.roll_att = None          # (C, n, 2) attitude along the terrain model's rollout
        self._chosen_att = None       # attitude per step of the chosen candidate (terrain selection)

    # ── model / data ─────────────────────────────────────────────────────────
    def set_model(self, path):
        """The model that must also agree (the deployed from-scratch / terrain checkpoint): a
        plain MLP, or a terrain model (TerrainMLP / TerrainSlipGP: terrain attribute, attitude());
        None = none yet (bootstrap). Loaded on the CPU, so this process never holds a CUDA
        context."""
        if path is None or (self.nn_path is not None and Path(path) == self.nn_path):
            if path is None:
                self.nn, self.nn_path = None, None
            return
        import torch
        try:
            m = torch.jit.load(str(path), map_location="cpu").eval()
            terrain = bool(getattr(m, "terrain", False))
            n_in = 2 * (self.history + 1) + (2 if terrain else 0)
            with torch.no_grad():
                out = m(torch.zeros(1, n_in))
                if terrain:
                    a = m.attitude(torch.zeros(1), torch.zeros(1), torch.zeros(1))
                    if tuple(a.shape) != (1, 2):
                        raise RuntimeError(f"attitude {tuple(a.shape)}, expected (1, 2)")
            if tuple(out.shape) != (1, 3 if terrain else 2):
                raise RuntimeError(f"output {tuple(out.shape)}, expected (1, {3 if terrain else 2})")
            self.nn, self.nn_path, self.nn_terrain = m, Path(path), terrain
            self.log(f"dynamics exploration: NN check uses {Path(path).name}"
                     f"{' (terrain model)' if terrain else ''}")
        except Exception as e:
            self.nn, self.nn_path, self.nn_terrain = None, None, False
            self.log(f"WARNING: dynamics exploration: cannot use {path} for the NN check ({e}) "
                     f"-- kinematics checks only")

    def _bag_windows_of(self, bag):
        """Selection windows of one bag: cmd_vel_out, + (terrain) the measured [pitch, roll] of
        /rover/pose at each command (recording times). A bag without /rover/pose gives none
        in terrain mode."""
        from rosbags.highlevel import AnyReader
        from rosbags.typesys import Stores, get_typestore
        if self._typestore is None:
            self._typestore = get_typestore(Stores.ROS2_JAZZY)
        rows, att = [], []
        with AnyReader([bag], default_typestore=self._typestore) as r:
            topics = (CMD_OUT_TOPIC, POSE_TOPIC) if self.terrain else (CMD_OUT_TOPIC,)
            conns = [c for c in r.connections if c.topic in topics]
            for conn, ts, raw in r.messages(connections=conns):
                m = r.deserialize(raw, conn.msgtype)
                if conn.topic == CMD_OUT_TOPIC:
                    rows.append((ts, m.twist.linear.x, m.twist.angular.z))
                else:
                    q = m.pose.orientation
                    att.append((ts, *quat_to_pitch_roll(q.x, q.y, q.z, q.w)))
        rows.sort()
        R = np.array(rows, np.float64).reshape(-1, 3)
        if not self.terrain:
            return windows(R[:, 1:], self.fmean, self.fstd, self.history, pad=False)
        if len(att) < 2:
            return np.zeros((0, self.dim), np.float32)
        A = np.array(sorted(att), np.float64)
        a = np.column_stack([np.interp(R[:, 0], A[:, 0], A[:, i]) for i in (1, 2)])
        return windows(R[:, 1:], self.fmean, self.fstd, self.history, pad=False, att=a)

    def dataset(self):
        """Input windows of every finished bag in bag_dir (cached per bag) + the trajectories
        driven since (self._extra; the bag being recorded, self.recording, is left out)."""
        for meta in self.bag_dir.rglob("metadata.yaml"):
            bag = meta.parent
            if bag in self._bag_windows or bag == self.recording:
                continue
            try:
                self._bag_windows[bag] = self._bag_windows_of(bag)
            except Exception as e:     # not cached: tried again next time
                self.log(f"WARNING: dynamics exploration: cannot read {bag.name} ({e})")
                continue
            if bag == self._extra_bag:
                self._extra, self._extra_bag = [], None   # that bag now holds them
        parts = list(self._bag_windows.values()) + self._extra
        return np.concatenate(parts) if parts else np.zeros((0, self.dim), np.float32)

    # ── feasibility ──────────────────────────────────────────────────────────
    def _clearance_many(self, X, Y, TH):
        """Footprint clearance (m to the nearest LETHAL cell) of many poses; 0 if off the map."""
        e = self.esc
        pts = np.vstack([e.fp_edge, np.zeros((1, 2))])
        c, s = np.cos(TH)[:, None], np.sin(TH)[:, None]
        wx = X[:, None] + c * pts[:, 0] - s * pts[:, 1]
        wy = Y[:, None] + s * pts[:, 0] + c * pts[:, 1]
        i = np.floor((wx - e.ox) / e.res).astype(int)
        j = np.floor((wy - e.oy) / e.res).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < e.lethal_dist.shape[1]) & (j < e.lethal_dist.shape[0])
        d = e.lethal_dist[j.clip(0, e.lethal_dist.shape[0] - 1), i.clip(0, e.lethal_dist.shape[1] - 1)]
        d = np.where(inside, d, 0.0)
        return d.min(1)

    @staticmethod
    def _integrate(pose, fwd, dth):
        """Poses after each step (displacement along the heading at the step's start, as in
        dynamics_retrain / NNDynamics). fwd, dth: (C, N)."""
        th = pose[2] + np.concatenate([np.zeros((fwd.shape[0], 1)), np.cumsum(dth, 1)], 1)
        x = pose[0] + np.concatenate([np.zeros((fwd.shape[0], 1)), np.cumsum(fwd * np.cos(th[:, :-1]), 1)], 1)
        y = pose[1] + np.concatenate([np.zeros((fwd.shape[0], 1)), np.cumsum(fwd * np.sin(th[:, :-1]), 1)], 1)
        return x, y, th

    def rollout_clearance(self, pose, att0=None):
        """(C, n_rollouts) minimum footprint clearance of every candidate per rollout
        [kinematics, wide turn, straight, NN (if any)]."""
        out = []
        for x, y, th in self.rollouts(pose, att0):
            out.append(self._clearance_many(x.ravel(), y.ravel(), th.ravel()).reshape(x.shape).min(1))
        return np.stack(out, 1)

    def rollouts(self, pose, att0=None):
        """Predicted paths of every candidate from pose: a list over [kinematics, wide turn,
        straight, NN (if any)] of (x, y, th) arrays (C, n + 1), one pose per DT from the start.
        att0: measured [pitch, roll] at pose (default: the node's latest) for a terrain model's
        step 0; its attitude along the rollout is kept in self.roll_att (C, n, 2)."""
        if att0 is None:
            att0 = getattr(self.node, "att", None)
        self.roll_att = None
        n = max(len(p) for p in self.profiles)
        P = np.zeros((len(self.cands), n, 2), np.float32)
        for k, p in enumerate(self.profiles):
            P[k, :len(p)] = p
        rollouts = [(P[..., 0] * DT, P[..., 1] * DT), (P[..., 0] * DT, P[..., 1] * DT * WIDE_YAW_GAIN),
                    (P[..., 0] * DT, np.zeros_like(P[..., 1]))]
        paths = [self._integrate(pose, fwd.astype(np.float64), dth.astype(np.float64))
                 for fwd, dth in rollouts]
        if self.nn is not None:
            import torch
            C = len(self.cands)
            hist = np.concatenate([np.zeros((C, self.history, 2), np.float32), P], 1)
            hn = (hist - self.fmean) / self.fstd
            X = np.stack([hn[:, k:k + self.history + 1].reshape(C, -1) for k in range(n)], 1)
            if not self.nn_terrain:
                with torch.no_grad():
                    corr = self.nn(torch.from_numpy(X.reshape(-1, X.shape[-1]))).numpy().reshape(C, n, 2)
                paths.append(self._integrate(pose, (P[..., 0] * DT + corr[..., 0]).astype(np.float64),
                                             (P[..., 1] * DT + corr[..., 1]).astype(np.float64)))
            else:
                paths.append(self._terrain_rollout(pose, att0, P, X))
        return paths

    def _terrain_rollout(self, pose, att0, P, X):
        """NNDynamics' terrain rollout: step k's input = command windows + [pitch, roll] at the
        start of the step (measured at step 0, the model's attitude() at the predicted pose after
        that); output [corr_fwd, lateral, corr_yaw]; lateral moves the rover sideways."""
        import torch
        C, n = P.shape[0], P.shape[1]
        x = np.full(C, float(pose[0]))
        y = np.full(C, float(pose[1]))
        th = np.full(C, float(pose[2]))
        xs, ys, ths = [x.copy()], [y.copy()], [th.copy()]
        atts = np.zeros((C, n, 2), np.float32)
        Xt = torch.from_numpy(np.ascontiguousarray(X, dtype=np.float32))
        with torch.no_grad():
            if att0 is None:     # no measured attitude: the map's at the start pose
                a0 = self.nn.attitude(*(torch.tensor([float(v)], dtype=torch.float32) for v in pose))[0]
            else:
                a0 = torch.tensor([float(att0[0]), float(att0[1])], dtype=torch.float32)
            for k in range(n):
                if k == 0:
                    a = a0.reshape(1, 2).expand(C, 2)
                else:
                    a = self.nn.attitude(torch.from_numpy(x.astype(np.float32)),
                                         torch.from_numpy(y.astype(np.float32)),
                                         torch.from_numpy(th.astype(np.float32)))
                atts[:, k] = a.numpy()
                pred = self.nn(torch.cat([Xt[:, k], a], 1)).numpy().astype(np.float64)
                fwd = P[:, k, 0] * DT + pred[:, 0]
                lat = pred[:, 1]
                c, s = np.cos(th), np.sin(th)
                x = x + fwd * c - lat * s
                y = y + fwd * s + lat * c
                th = th + P[:, k, 1] * DT + pred[:, 2]
                xs.append(x.copy()), ys.append(y.copy()), ths.append(th.copy())
        self.roll_att = atts
        return np.stack(xs, 1), np.stack(ys, 1), np.stack(ths, 1)

    # ── selection ────────────────────────────────────────────────────────────
    def _cand_windows(self, k, att0):
        """Selection windows of candidate k: its command windows, + (terrain) the attitude per
        step along the terrain model's rollout, or the measured one at the start (constant)."""
        if not self.terrain:
            return self.cand_win[k]
        return windows(self.profiles[k], self.fmean, self.fstd, self.history,
                       att=self._cand_att(k, att0))

    def _cand_att(self, k, att0):
        n = len(self.profiles[k])
        if self.roll_att is not None:
            return self.roll_att[k, :n]
        a0 = np.asarray(att0 if att0 is not None else (0.0, 0.0), np.float32).reshape(1, 2)
        return np.repeat(a0, n, 0)

    def _scores(self, idx, data, att0=None):
        """Novelty of candidates idx (higher = less like the data so far)."""
        if len(data) == 0 or self.select == "random":
            return np.zeros(len(idx))
        D = data.astype(np.float32)
        if self.select == "cosine":
            Dn = D / np.maximum(np.linalg.norm(D, axis=1, keepdims=True), 1e-6)
        out = []
        for k in idx:
            W = self._cand_windows(k, att0)
            if len(W) == 0:
                out.append(-np.inf)
                continue
            best = []
            for a in range(0, len(W), 256):
                w = W[a:a + 256]
                if self.select == "cosine":
                    wn = w / np.maximum(np.linalg.norm(w, axis=1, keepdims=True), 1e-6)
                    best.append(-(wn @ Dn.T).max(1))          # - highest similarity
                else:
                    d2 = (w * w).sum(1)[:, None] - 2 * w @ D.T + (D * D).sum(1)[None]
                    best.append(np.sqrt(np.maximum(d2.min(1), 0.0)))
            out.append(float(np.concatenate(best).mean()))
        return np.array(out)

    def feasible(self, pose, att0=None):
        """(indices of the feasible candidates, clearance array) at pose."""
        if not self.esc._load_costmap():
            return [], None
        clr = self.rollout_clearance(pose, att0)
        return [k for k in range(len(self.cands)) if clr[k].min() >= MIN_CLEARANCE], clr

    def choose(self, pose):
        """Returns (candidate index or None, info dict)."""
        att0 = getattr(self.node, "att", None)
        ok, clr = self.feasible(pose, att0)
        info = {"n_feasible": len(ok), "rollouts": 0 if clr is None else clr.shape[1]}
        if not ok:
            return None, info
        data = self.dataset() if self.select != "random" else None
        if self.select == "random" or len(data) == 0:   # no data yet: nothing to compare with
            k = random.choice(ok)
            info["score"] = float("nan")
        else:
            sc = self._scores(ok, data, att0)
            j = int(np.argmax(sc))
            k = ok[j]
            info["score"] = float(-sc[j]) if self.select == "cosine" else float(sc[j])
            info["n_data"] = len(data)
        info["clearance"] = float(clr[k].min())
        self._chosen_att = self._cand_att(k, att0) if self.terrain else None
        return k, info

    # ── driving ──────────────────────────────────────────────────────────────
    def drive(self, k):
        """Drive candidate k (already chosen at the current pose). Returns (outcome, min
        clearance seen, seconds held)."""
        vx, wz = self.cands[k]
        t0 = time.monotonic()
        min_clr = math.inf
        outcome = "done"
        while time.monotonic() - t0 < self.hold_s:
            self.esc._cmd(vx, wz)
            rclpy.spin_once(self.node, timeout_sec=CMD_PERIOD)
            if self.node.safety_stop:
                outcome = "safety_stop"
                break
            p = self.node.pose()
            if p is None or time.monotonic() - getattr(self.node, "pose_stamp", 0.0) > POSE_STALE_S:
                outcome = "pose_lost"
                break
            c = self.esc._clearance(p)
            min_clr = min(min_clr, c)
            if c < ABORT_CLEARANCE:
                outcome = f"cancelled_{c:.2f}m"
                break
        held = time.monotonic() - t0
        self.esc._settle()       # zero until the applied command is ~0 (ramp-down recorded)
        p = self.node.pose()
        if p is not None:
            min_clr = min(min_clr, self.esc._clearance(p))
        # the windows of this trajectory count for the next choice in the same block
        prof = applied_profile(vx, wz, min(held, self.hold_s))
        att = None
        if self._chosen_att is not None:
            att = self._chosen_att[:len(prof)]
            if len(att) < len(prof):
                att = np.concatenate([att, np.repeat(att[-1:], len(prof) - len(att), 0)])
        self._extra.append(windows(prof, self.fmean, self.fstd, self.history, att=att))
        self._extra_bag = self.recording
        return outcome, min_clr, held

    def run_one(self):
        """Stop, choose and drive one trajectory. Returns a dict for dynamics_exploration.csv
        (outcome "none_feasible" if nothing was driven)."""
        self.esc._settle()
        pose = self.node.pose()
        if pose is None:
            return {"outcome": "no_pose"}
        k, info = self.choose(pose)
        row = {"x0": pose[0], "y0": pose[1], "yaw0": pose[2], "select": self.select,
               "n_feasible": info["n_feasible"], "rollouts": info["rollouts"]}
        if k is None:
            row["outcome"] = "none_feasible"
            return row
        vx, wz = self.cands[k]
        score = "" if math.isnan(info["score"]) else f" {info['score']:.3f}"
        self.log(f"dynamics exploration: vx {vx:+.2f} m/s, wz {wz:+.2f} rad/s for {self.hold_s:g} s "
                 f"({self.select}{score}, {info['n_feasible']}/{len(self.cands)} feasible, "
                 f"predicted clearance >= {info['clearance']:.2f} m)")
        t_start = time.time()
        outcome, min_clr, held = self.drive(k)
        row.update(vx=vx, wz=wz, score=info["score"], pred_clearance=info["clearance"],
                   outcome=outcome, min_clearance=min_clr, held_s=held, t_start=t_start,
                   t_end=time.time())
        p = self.node.pose()
        if p is not None:
            row.update(x1=p[0], y1=p[1], yaw1=p[2])
        self.log(f"dynamics exploration: {outcome} after {held:.1f} s, min clearance {min_clr:.2f} m")
        return row

    # ── repositioning (waypoint_mode dyn) ────────────────────────────────────
    def open_spot(self, min_centre_clearance=0.95):
        """A random point whose centre is >= min_centre_clearance from every LETHAL cell (the
        footprint's circumscribed radius 0.44 + MIN_CLEARANCE: any heading is feasible there).
        None if there is none."""
        if not self.esc._load_costmap():
            return None
        e = self.esc
        jj, ii = np.nonzero(e.lethal_dist >= min_centre_clearance)
        if len(ii) == 0:
            return None
        k = random.randrange(len(ii))
        return (e.ox + (ii[k] + 0.5) * e.res, e.oy + (jj[k] + 0.5) * e.res)


CSV_FIELDS = ["bag", "n", "select", "outcome", "vx", "wz", "score", "n_feasible", "rollouts",
              "pred_clearance", "min_clearance", "held_s", "x0", "y0", "yaw0", "x1", "y1", "yaw1",
              "t_start", "t_end"]


def append_csv(bag_dir: Path, bag_name: str, n: int, row: dict):
    path = Path(bag_dir) / "dynamics_exploration.csv"
    new = not path.exists()
    with open(path, "a") as f:
        if new:
            f.write(",".join(CSV_FIELDS) + "\n")
        vals = {"bag": bag_name, "n": n, **row}
        f.write(",".join("" if vals.get(k) is None else
                         (f"{vals[k]:.4f}" if isinstance(vals[k], float) else str(vals[k]))
                         for k in CSV_FIELDS) + "\n")
