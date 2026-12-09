#!/usr/bin/env python3
"""Held-out check of the fixed terrain model (train_fixed_terrain.py) against kinematics and other
terrain checkpoints.

  normal driving  (rosbags_12_06_26_test_set, all bags): 1-step yaw-rate / speed RMSE (teacher
                  forced, as dynamics_retrain) and the 2.5 s open-loop rollout of the recorded
                  cmd_vel_out the way NNDynamics rolls out (step 0 measured pitch / roll, then
                  model.attitude() at the predicted pose): end position / heading error
  tight turns     (turn-data round 2): every command rolled out over its whole length from its start:
                  end position / heading error, predicted vs measured radius in its steady part

    PYTHONPATH=~/CubeRover_waypoint/src/nav2_stack:$PYTHONPATH ~/cuda_end/bin/python \
        scripts/fixed_model/eval_fixed.py FIXED.pt [NAME=OTHER.pt ...]
"""
import json
import sys
from pathlib import Path

import numpy as np
import torch

from nav2_stack import dynamics_retrain as dr

AL = Path.home() / "AL_scripts"
TEST_SET = AL / "rosbags_12_06_26_test_set"
TURN_BAGS = [AL / "turn_data_12_09_1756" / "bag_175940"]
FMEAN = np.array([0.00372449, -0.03188930], np.float32)
FSTD = np.array([0.19342424, 0.31374899], np.float32)
STRIDE = 5
dr.set_history(4)
dr.set_terrain(True)
L, H, DT = dr.LOOKBACK, dr.HORIZON, dr.DT


def segments(bags, ts):
    out = []
    for b in bags:
        s, _ = dr.extract_trajectory(b, ts, None, False)
        for sg in s or []:
            if not (np.abs(sg["data"][:, dr.ATT_COLS]) > np.radians(25)).any():
                out.append(sg)
    return out


@torch.no_grad()
def corr(model, cn, att):
    if model is None:
        return np.zeros((len(cn), 3))
    return model(torch.cat([torch.from_numpy(cn), torch.from_numpy(att)], 1)).numpy().astype(np.float64)


@torch.no_grad()
def rollout(model, W, n):
    """W (B, L + n + 1, N_COLS) windows: roll n steps from row L. Returns (x, y, th) (B, n + 1)."""
    B = len(W)
    cmd = W[:, :, [dr.COL_VX_CMD, dr.COL_WZ_CMD]]
    cn = ((cmd - FMEAN) / FSTD).astype(np.float32)
    x = W[:, L, dr.COL_X].astype(np.float64)
    y = W[:, L, dr.COL_Y].astype(np.float64)
    th = W[:, L, dr.COL_YAW].astype(np.float64)
    xs, ys, ths = [x], [y], [th]
    for k in range(n):
        if model is None:
            a = np.zeros((B, 2), np.float32)
        elif k == 0:
            a = W[:, L, dr.ATT_COLS].astype(np.float32)
        else:
            a = model.attitude(torch.from_numpy(x.astype(np.float32)), torch.from_numpy(y.astype(np.float32)),
                               torch.from_numpy(th.astype(np.float32))).numpy()
        c = corr(model, cn[:, k:k + L + 1].reshape(B, -1), a)
        fwd = cmd[:, L + k, 0] * DT + c[:, 0]
        lat = c[:, 1]
        x = x + fwd * np.cos(th) - lat * np.sin(th)
        y = y + fwd * np.sin(th) + lat * np.cos(th)
        th = th + cmd[:, L + k, 1] * DT + c[:, 2]
        xs.append(x), ys.append(y), ths.append(th)
    return np.stack(xs, 1), np.stack(ys, 1), np.stack(ths, 1)


def one_step(model, segs):
    X, A, Y = [], [], []
    for s in segs:
        d = s["data"]
        cn = ((d[:, [dr.COL_VX_CMD, dr.COL_WZ_CMD]] - FMEAN) / FSTD).astype(np.float32)
        for j in range(L, len(d) - 1):
            if abs(d[j, dr.COL_VX_CMD]) <= dr.STAT_VX and abs(d[j, dr.COL_WZ_CMD]) <= dr.STAT_WZ:
                continue
            X.append(cn[j - L:j + 1].ravel()), A.append(d[j, dr.ATT_COLS])
            Y.append([d[j + 1, dr.COL_DFWD], d[j + 1, dr.COL_DYAW], d[j, dr.COL_VX_CMD], d[j, dr.COL_WZ_CMD]])
    X, A, Y = np.array(X, np.float32), np.array(A, np.float32), np.array(Y)
    c = corr(model, X, A)
    ev = (Y[:, 2] * DT + c[:, 0] - Y[:, 0]) / DT
    ew = (Y[:, 3] * DT + c[:, 2] - Y[:, 1]) / DT
    return float(np.sqrt(np.mean(ew ** 2))), float(np.sqrt(np.mean(ev ** 2)))


def head_err(a, b):
    return np.degrees(np.abs(np.remainder(a - b + np.pi, 2 * np.pi) - np.pi))


def normal_driving(model, segs):
    W = np.array([s["data"][i:i + L + H + 1] for s in segs for i in range(0, len(s["data"]) - (L + H), STRIDE)],
                 np.float32)
    x, y, th = rollout(model, W, H)
    pe = np.hypot(x[:, -1] - W[:, -1, dr.COL_X], y[:, -1] - W[:, -1, dr.COL_Y])
    yaw, spd = one_step(model, segs)
    return dict(yaw1=yaw, spd1=spd, pos25=float(pe.mean()), head25=float(head_err(th[:, -1], W[:, -1, dr.COL_YAW]).mean()))


def radius(x, y, th, i0):
    """steady radius from i0 on: path length / heading change."""
    s = np.hypot(np.diff(x[i0:]), np.diff(y[i0:])).sum()
    dth = abs(th[-1] - th[i0])
    return s / dth if dth > 1e-3 else np.inf


def tight_turns(model, segs):
    res = []
    for s in segs:
        d = s["data"]
        if len(d) < L + 20:
            continue
        n = len(d) - L - 1
        W = d[None].astype(np.float32)
        x, y, th = rollout(model, W, n)
        x, y, th = x[0], y[0], th[0]
        mx, my, mth = d[L:, dr.COL_X], d[L:, dr.COL_Y], d[L:, dr.COL_YAW]
        k25 = min(25, n)
        wz = d[L + n // 2, dr.COL_WZ_CMD]
        ramp = int(abs(wz) / 0.4 / DT) + 3       # steady after the 0.4 rad/s^2 ramp
        res.append(dict(vx=float(d[L + n // 2, dr.COL_VX_CMD]), wz=float(wz),
                        end=float(np.hypot(x[-1] - mx[-1], y[-1] - my[-1])),
                        e25=float(np.hypot(x[k25] - mx[k25], y[k25] - my[k25])),
                        head=float(head_err(th[-1], mth[-1])),
                        r_pred=radius(x, y, th, ramp), r_meas=radius(mx, my, mth, ramp)))
    return res


def main():
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.ROS2_JAZZY)
    models = {"kinematics": None, "fixed": torch.jit.load(sys.argv[1], map_location="cpu").eval()}
    for a in sys.argv[2:]:
        name, p = a.split("=", 1)
        models[name] = torch.jit.load(p, map_location="cpu").eval()
    norm_segs = segments(sorted(b for b in TEST_SET.iterdir() if (b / "metadata.yaml").exists()), ts)
    turn_segs = segments(TURN_BAGS, ts)
    print(f"normal driving: {len(norm_segs)} segments; tight turns: {len(turn_segs)} commands\n")
    print(f"{'model':>14s} | normal: 1-step yaw rad/s  speed m/s  2.5 s pos m  head deg | turns: 2.5 s pos m  "
          f"end pos m  end head deg  radius err")
    out = {}
    for name, m in models.items():
        nd = normal_driving(m, norm_segs)
        tt = tight_turns(m, turn_segs)
        rerr = np.median([abs(r["r_pred"] - r["r_meas"]) / r["r_meas"] for r in tt])
        out[name] = dict(normal=nd, turns=tt)
        print(f"{name:>14s} | {nd['yaw1']:22.4f} {nd['spd1']:10.4f} {nd['pos25']:12.3f} {nd['head25']:9.2f} | "
              f"{np.mean([r['e25'] for r in tt]):17.3f} {np.mean([r['end'] for r in tt]):10.3f} "
              f"{np.mean([r['head'] for r in tt]):13.1f} {100 * rerr:9.0f} %")
    print("\ntight turns per command (radius measured / predicted by the fixed model / kinematics-commanded):")
    for r, rk in zip(out["fixed"]["turns"], out["kinematics"]["turns"]):
        print(f"  {r['vx']:+.2f} {r['wz']:+.2f}: measured {r['r_meas']:.2f} m, fixed {r['r_pred']:.2f} m "
              f"(end error {r['end']:.2f} m; kinematics {rk['end']:.2f} m)")
    json.dump(out, open(Path(sys.argv[1]).with_suffix(".eval.json"), "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
