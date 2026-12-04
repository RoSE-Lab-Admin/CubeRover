#!/usr/bin/env python3
"""Rigid body -> rover centre offset of the old OptiTrack asset (/FitRosey_V1, bags before 10/28),
estimated from the motion alone (no marker data was recorded then).

Unknowns (2D; the October floor was flat): psi = rigid-body yaw - rover yaw, r = rover centre
in the rigid-body frame. For a given psi the rover-centre displacement of every 0.1 s step is
linear in r, so per psi one least-squares fit of
  - the rover centre has no lateral velocity (+ a nuisance term ~ vx * wz for outward skid in
    fast turns), and
  - forward speed is the same for left and right turns at the same (vx, |wz|) command
    (the rover is left/right symmetric): per command bin one unknown mean speed,
and psi = the grid value with the smallest lateral residual (sign fixed by forward motion
agreeing with vx).

Check on /FitRosey_passive data with the known 11/22 marker calibration (config/rover_geometry.yaml:
psi +5.88 deg, r (0.163, 0.107)): 12_02 kinematics gp / lm gave +5.60 / +5.50 deg,
(0.154, 0.109) / (0.152, 0.124) m -- within 0.3 deg and 1-2 cm.
V1 (12/04): per folder psi +0.75..+1.20 deg, r (0.087..0.125, 0.008..0.045); pooled over the 6
October folders (arc_tests_1009c held out): psi +1.10 deg, r (0.095, 0.021) m -> v1_calib.json.

    scripts/al_analysis/dyn_replay/calib_v1.py [--write] FOLDER ...   (CACHE/raw/<folder>.pkl,
    from extract.py --raw; per folder, then pooled; --write: pooled -> v1_calib.json)
System python (numpy) is enough.
"""
import json
import pickle
import sys

import numpy as np

from common import CACHE, V1_CALIB


def steps(segs):
    """(N, 9) per-step rows [x, y, yaw, dx, dy, yaw0, yaw1, vx_cmd, wz_cmd] of commanded steps
    without mocap jumps."""
    rows = []
    for d in segs:
        x, y, th = (d[:, i].astype(float) for i in range(3))
        vx, wz = d[:, 3].astype(float), d[:, 4].astype(float)
        rows.append(np.column_stack([x[:-1], y[:-1], th[:-1], x[1:] - x[:-1], y[1:] - y[:-1],
                                     th[:-1], th[1:], vx[:-1], wz[:-1]]))
    R = np.concatenate(rows)
    moving = (abs(R[:, 7]) > 0.02) | (abs(R[:, 8]) > 0.02)
    ok = moving & (np.hypot(R[:, 3], R[:, 4]) < 0.05) & (abs(R[:, 6] - R[:, 5]) < 0.2)
    return R[ok]


def fit(R, psi):
    """Least squares for r at this psi. Returns (r, lateral mse, symmetry mse, forward sign
    agreement with vx, number of symmetry rows)."""
    dxm, dym, th0, th1, vx, wz = R[:, 3], R[:, 4], R[:, 5], R[:, 6], R[:, 7], R[:, 8]
    h = th0 - psi
    c, s = np.cos(h), np.sin(h)
    m11 = np.cos(th1) - np.cos(th0)
    m12 = -(np.sin(th1) - np.sin(th0))
    m21 = np.sin(th1) - np.sin(th0)
    m22 = m11
    fa, la = c * dxm + s * dym, -s * dxm + c * dym                  # displacement, r = 0
    fb = np.column_stack([c * m11 + s * m21, c * m12 + s * m22])    # d(displacement)/dr
    lb = np.column_stack([-s * m11 + c * m21, -s * m12 + c * m22])
    turn = abs(wz) > 0.1
    key = np.round(vx / 0.05).astype(int) * 100 + np.round(abs(wz) / 0.1).astype(int)
    keys, inv = np.unique(key[turn], return_inverse=True)
    sg = np.sign(wz[turn])
    good = np.array([(sg[inv == i] > 0).sum() > 20 and (sg[inv == i] < 0).sum() > 20
                     for i in range(len(keys))], dtype=bool)
    sel = good[inv]
    ti = np.flatnonzero(turn)[sel]
    binid = np.unique(inv[sel], return_inverse=True)[1]
    nb = int(binid.max()) + 1 if len(binid) else 0
    nL, nF = len(R), len(ti)
    A = np.zeros((nL + nF, 3 + nb))
    b = np.zeros(nL + nF)
    A[:nL, 0:2] = lb
    A[:nL, 2] = vx * wz * 0.1
    b[:nL] = -la
    A[nL:, 0:2] = fb[ti]
    A[nL + np.arange(nF), 3 + binid] = -1
    b[nL:] = -fa[ti]
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = A @ sol - b
    fwd = abs(vx) > 0.05
    sgn = np.mean(np.sign(fa + fb @ sol[:2])[fwd] * np.sign(vx[fwd]))
    return sol[:2], np.mean(res[:nL] ** 2), (np.mean(res[nL:] ** 2) if nF else 0.0), sgn, nF


def estimate(R, coarse=np.arange(-180, 180, 2.0), fine_half=2.0, fine_step=0.05):
    best = None
    for psi in np.radians(coarse):
        r, el, _, sgn, _ = fit(R, psi)
        if sgn > 0.5 and (best is None or el < best[1]):
            best = (psi, el, r)
    for psi in best[0] + np.radians(np.arange(-fine_half, fine_half + 1e-9, fine_step)):
        r, el, _, sgn, _ = fit(R, psi)
        if sgn > 0.5 and el < best[1]:
            best = (psi, el, r)
    return best


def load(name):
    d = pickle.load(open(CACHE / "raw" / f"{name}.pkl", "rb"))
    return [s for v in d.values() for s in v]


if __name__ == "__main__":
    names = [a for a in sys.argv[1:] if not a.startswith("--")]
    allsegs = []
    for n in names:
        segs = load(n)
        allsegs += segs
        psi, el, r = estimate(steps(segs))
        print(f"{n:45s} psi {np.degrees(psi):+6.2f} deg  r ({r[0]:+.3f}, {r[1]:+.3f}) m  "
              f"lateral rms {np.sqrt(el) * 10:.4f} m/s")
    if len(names) > 1:
        psi, el, r = estimate(steps(allsegs))
        print(f"{'pooled':45s} psi {np.degrees(psi):+6.2f} deg  r ({r[0]:+.3f}, {r[1]:+.3f}) m")
        if "--write" in sys.argv:
            json.dump({"psi_rad": float(psi), "psi_deg": float(np.degrees(psi)),
                       "r_m": [float(r[0]), float(r[1])], "folders": names,
                       "note": "rigid-body yaw - rover yaw; rover centre in the rigid-body frame"},
                      open(V1_CALIB, "w"), indent=1)
            print(f"-> {V1_CALIB}")
