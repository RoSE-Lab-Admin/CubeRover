"""waypoint_mode gp_novel: how new the dynamics-model inputs along a candidate path would be.

gp_explorer_gpu.py --novelty-weight W scores every candidate goal by
    (1 - W) * coverage + W * novelty,
both rescaled to 0..1 over the candidates of that decision (min / max), coverage = Cohn ALC per
metre of the planned path. This module gives the novelty:

  1. predicted commands (the applied [vx, wz] the dynamics NN would see, cmd_vel_out at DT) for
     following the planned path (x, y, yaw per pose; direction from the pose heading vs the
     motion):
       vx: ramped by the base controller's rate limiter (RAMP_AX) to +-VMAX in the path's
           direction, braking to 0 before every cusp, and to 0 once the rover is within the goal
           checker's GOAL_TOL of the goal (the trial ends there)
       wz: the command the controller's CURRENT dynamics model says gives the path's yaw change
           (curvature LOOK m ahead x |vx|): kinematics (no model) -> wz = |vx| * curvature; NN
           (from-scratch checkpoint, terrain model, pre-trained) -> inverted in steady state
           (the candidate command held over the model's whole input window; a jump from the
           previous command never happens with the ramp and is out of the model's training
           distribution), clipped to +-WMAX, then ramped (RAMP_AZ). No fitted constants: the
           model is the only source of the rover's dynamics (12/13).
     Terrain models: [pitch, roll] along the path from the model's own height map (attitude()).
  2. input windows of those commands (dynamics_explorer.windows: the NN's normalized [vx, wz]
     history (+ [pitch, roll] / ATT_SCALE for terrain runs), from rest)
  3. novelty = mean over the windows of the mean distance to the K_NEAREST nearest windows of
     every bag recorded in bag_dir so far (dynamics_explorer.DynamicsExplorer.dataset()).

12/13 offline check on 4 GP runs (243 trials): the predicted wz matched MPPI's with R^2 0.78-0.83
(inverted deployed model), and the novelty ranking of a run's paths from predicted vs actual
commands correlated 0.67-0.79 (Spearman). Not predicted: MPPI's corrections (wiggle on straights,
start corrections) and replans.
"""
from pathlib import Path

import numpy as np

from nav2_stack.dynamics_explorer import DynamicsExplorer, windows
from nav2_stack.escape import RAMP_AX, RAMP_AZ

DT = 0.1           # s, cmd_vel_out / NN step
VMAX = 0.2         # m/s, nav2_param2.yaml FollowPath vx_max / -vx_min
WMAX = 1.0         # rad/s, FollowPath wz_max
GOAL_TOL = 0.5     # m, general_goal_checker xy_goal_tolerance: the trial ends within this of the goal
DS = 0.05          # m, path resampling
LOOK = 0.15        # m, curvature taken this far ahead (MPPI anticipates turns)
SMOOTH = 0.15      # m, +- window of the curvature moving average
STAT_V = 0.02      # m/s: slower steps get no turn command
K_NEAREST = 5      # novelty: mean distance to this many nearest recorded windows
BISECT_ITERS = 9   # steady-state inversion resolution 2 * WMAX / 2^9 = 0.004 rad/s
MAX_STEPS = 1500   # 150 s


def resample(P: np.ndarray) -> dict:
    """Planned path (N, 3) [x, y, yaw] -> uniform arc length DS: x, y, yaw (unwrapped), dir
    (+1 forward / -1 reverse: motion vs the pose heading), curvature (dyaw/ds, smoothed)."""
    P = np.asarray(P, np.float64)
    d = np.hypot(*np.diff(P[:, :2], axis=0).T)
    P = P[np.r_[True, d > 1e-4]]
    if len(P) < 2:
        return None
    seg = np.diff(P[:, :2], axis=0)
    s = np.r_[0.0, np.cumsum(np.hypot(*seg.T))]
    dirn = np.sign(np.cos(np.arctan2(seg[:, 1], seg[:, 0]) - P[:-1, 2]))
    dirn[dirn == 0] = 1.0
    S = np.arange(0.0, s[-1] + 1e-9, DS)
    seg_i = np.clip(np.searchsorted(s, S, side="right") - 1, 0, len(dirn) - 1)
    yaw = np.interp(S, s, np.unwrap(P[:, 2]))
    k = np.r_[np.diff(yaw) / DS, 0.0] if len(S) > 1 else np.zeros(1)
    n = max(1, int(round(SMOOTH / DS)))
    k = np.convolve(np.pad(k, n, mode="edge"), np.ones(2 * n + 1) / (2 * n + 1), mode="valid")
    return dict(s=S, x=np.interp(S, s, P[:, 0]), y=np.interp(S, s, P[:, 1]), yaw=yaw,
                dir=dirn[seg_i], k=k, L=float(s[-1]))


def speed_profile(g: dict):
    """Applied vx per step and the path position s at each step (independent of the turn command)."""
    S, gx, gy = g["s"], g["x"][-1], g["y"][-1]
    cusps = S[np.r_[False, np.diff(g["dir"]) != 0]]
    s, v, arrived = 0.0, 0.0, False
    vs, ss = [], []
    for _ in range(MAX_STEPS):
        i = min(int(round(s / DS)), len(S) - 1)
        if not arrived and np.hypot(g["x"][i] - gx, g["y"][i] - gy) < GOAL_TOL:
            arrived = True
        if arrived:
            vt = 0.0
        else:
            d = g["dir"][i]
            nxt = cusps[cusps > s + 1e-6]
            dist = (nxt[0] if len(nxt) else g["L"]) - s
            if dist < 1e-3 and abs(v) < 1e-6:        # stopped at the cusp: continue past it
                s += 2e-3
                continue
            vt = d * min(VMAX, np.sqrt(2.0 * RAMP_AX * max(dist, 0.0)))
            if np.sign(v) == -d and abs(v) > 1e-6:   # brake before reversing
                vt = 0.0
        v += float(np.clip(vt - v, -RAMP_AX * DT, RAMP_AX * DT))
        if arrived and abs(v) < 1e-6:
            break
        vs.append(v)
        ss.append(s)
        s = min(s + abs(v) * DT, g["L"])
    return np.array(vs), np.array(ss)


class ControllerModel:
    """The dynamics model the controller runs: path None = kinematics; else a TorchScript MLP /
    TerrainMLP / slip GP (dynamics_retrain), loaded on the CPU (the GPU belongs to MPPI)."""

    def __init__(self, path, fmean, fstd):
        self.fmean = np.asarray(fmean, np.float32)
        self.fstd = np.asarray(fstd, np.float32)
        self.m, self.L, self.terrain, self.name = None, 0, False, "kinematics"
        if path:
            import torch
            self.torch = torch
            self.m = torch.jit.load(str(path), map_location="cpu").eval()
            self.L = int(getattr(self.m, "history_steps", 0))
            self.terrain = bool(getattr(self.m, "terrain", False))
            self.name = Path(path).name

    def attitude(self, x, y, yaw):
        """(N, 2) [pitch, roll] from the terrain model's height map."""
        t = self.torch
        with t.no_grad():
            return self.m.attitude(t.as_tensor(x, dtype=t.float32), t.as_tensor(y, dtype=t.float32),
                                   t.as_tensor(yaw, dtype=t.float32)).numpy().astype(np.float32)

    def _yaw_change(self, v, w, att):
        """Steady-state yaw change over one step for commands (v, w) held over the whole window."""
        t = self.torch
        cmd = (np.column_stack([v, w]).astype(np.float32) - self.fmean) / self.fstd
        x = np.tile(cmd, (1, self.L + 1))
        if self.terrain:
            x = np.column_stack([x, att])
        with t.no_grad():
            c = self.m(t.from_numpy(x.astype(np.float32))).numpy()
        return w * DT + c[:, -1]

    def invert(self, v, want, att=None):
        """wz per step whose (steady-state) yaw change is `want` at speed v."""
        v, want = np.asarray(v, np.float64), np.asarray(want, np.float64)
        w = np.zeros(len(v))
        mov = np.abs(v) > STAT_V
        if not mov.any():
            return w
        if self.m is None:
            w[mov] = np.clip(want[mov] / DT, -WMAX, WMAX)
            return w
        vm, tm = v[mov], want[mov]
        am = None if att is None else np.asarray(att, np.float32)[mov]
        lo, hi = np.full(len(vm), -WMAX), np.full(len(vm), WMAX)
        f_lo, f_hi = self._yaw_change(vm, lo, am), self._yaw_change(vm, hi, am)
        incr = f_hi >= f_lo                                  # yaw change grows with wz (normal)
        for _ in range(BISECT_ITERS):
            mid = 0.5 * (lo + hi)
            below = self._yaw_change(vm, mid, am) < tm
            go_up = below == incr
            lo, hi = np.where(go_up, mid, lo), np.where(go_up, hi, mid)
        w[mov] = 0.5 * (lo + hi)
        return w


def predict_commands(P: np.ndarray, model: ControllerModel, att0=None):
    """Applied [vx, wz] per DT for following plan P (N, 3), and [pitch, roll] per step (terrain
    model: its height map along the path; else att0 held; None if neither)."""
    g = resample(P)
    if g is None:
        return np.zeros((0, 2), np.float32), None
    v, s = speed_profile(g)
    if len(v) == 0:
        return np.zeros((0, 2), np.float32), None
    i = np.clip(np.round(s / DS).astype(int), 0, len(g["s"]) - 1)
    j = np.clip(np.round((s + LOOK) / DS).astype(int), 0, len(g["s"]) - 1)
    want = np.abs(v) * g["k"][j] * DT
    if model.terrain:
        att = model.attitude(g["x"][i], g["y"][i], g["yaw"][i])
    elif att0 is not None:
        att = np.repeat(np.asarray(att0, np.float32)[None], len(v), 0)
    else:
        att = None
    wt = model.invert(v, want, att if model.terrain else None)
    w, ws = 0.0, []
    for target in wt:
        w += float(np.clip(target - w, -RAMP_AZ * DT, RAMP_AZ * DT))
        ws.append(w)
    vv = list(v)
    while abs(w) > 1e-6:                     # stopped: the turn command ramps back to 0
        w += float(np.clip(-w, -RAMP_AZ * DT, RAMP_AZ * DT))
        ws.append(w)
        vv.append(0.0)
    if att is not None and len(ws) > len(att):
        att = np.vstack([att, np.repeat(att[-1:], len(ws) - len(att), 0)])
    return np.column_stack([vv, ws]).astype(np.float32), att


def novelty_scores(paths, model_path, bag_dir: Path, fmean, fstd, history: int, terrain: bool,
                   att0=None, log=print):
    """Novelty of every candidate path (list of (N, 3) [x, y, yaw]) against the input windows of
    every bag in bag_dir. Returns (scores, info dict)."""
    from scipy.spatial import cKDTree
    model = ControllerModel(model_path, fmean, fstd)
    ref = DynamicsExplorer(None, None, Path(bag_dir), fmean, fstd, history=history,
                           terrain=terrain, log=log).dataset()
    tree = cKDTree(ref) if len(ref) >= K_NEAREST else None
    fm, fs = np.asarray(fmean, np.float32), np.asarray(fstd, np.float32)
    scores, n_steps, wz_max = [], [], []
    for P in paths:
        cmds, att = predict_commands(P, model, att0 if terrain else None)
        W = windows(cmds, fm, fs, history, pad=True, att=att if terrain else None)
        n_steps.append(len(cmds))
        wz_max.append(float(np.abs(cmds[:, 1]).max()) if len(cmds) else 0.0)
        if tree is None or len(W) == 0:
            scores.append(0.0)
            continue
        d, _ = tree.query(W, k=K_NEAREST)
        scores.append(float(np.mean(d)))
    return np.array(scores), dict(model=model.name, n_ref=len(ref), n_steps=n_steps, wz_max=wz_max)


def minmax(a):
    """Rescale to 0..1 over the candidates (all 0 if they are all equal)."""
    a = np.asarray(a, np.float64)
    span = a.max() - a.min() if len(a) else 0.0
    return (a - a.min()) / span if span > 1e-12 else np.zeros_like(a)
