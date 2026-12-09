#!/usr/bin/env python3
"""Analyse a dyn_command_test.py session: how the rover really drove each held command, compared
with the predicted paths the safety check used (kinematics, wide turn, NN).

Per command (DIR/analysis/summary.csv, printed):
  lag        s from the first /cmd_vel of the command to the first non-zero applied command
             (cmd_vel_out): network + controller delay (the predictions start at that moment)
  ramp_err   largest |applied - simulated rate limiter| (vx m/s, wz rad/s): checks the rate-limiter
             model the predictions use
  v, w       measured forward speed and yaw rate in the steady part of the hold (after both ramps)
  speed_gain, yaw_gain = v / vx, w / wz (kinematics assumes 1, the wide-turn check --wide-yaw-gain)
  r_real     measured turn radius |v / w| vs r_cmd = |vx / wz| (= the kinematics radius)
  err25_*    position error 2.5 s after the start (MPPI's horizon) per predicted path
  err_end_*  position / heading error at the end (rover stopped) per predicted path
  min_clr    measured footprint clearance vs the smallest predicted one
Plots: DIR/analysis/paths.png (every command in its start frame: measured vs predicted paths)
and gains.png (yaw gain vs commanded yaw rate, per speed and gear).

    source /opt/ros/jazzy/setup.bash
    python3 scripts/dyn_test/analyze_dyn_test.py DIR        (system python: rosbag2_py, matplotlib)
"""
import csv
import math
import pickle
import sys
from pathlib import Path

import numpy as np

POSE_TOPIC = "/rover/pose"
CMD_OUT = "/roseybot_base_controller/cmd_vel_out"
CMD = "/cmd_vel"
RAMP_AX, RAMP_AZ = 0.5, 0.211666666667          # sessions before 12/09 (later ones store their ramp_az)
COLORS = {"measured": "#222222", "kinematics": "#257de0", "wide_turn": "#f47230", "straight": "#6a4ce2",
          "nn": "#00b894"}


def read_bag(bag_dir):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from geometry_msgs.msg import PoseStamped, TwistStamped
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap"),
           rosbag2_py.ConverterOptions("", ""))
    have = {t.name for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in (POSE_TOPIC, CMD_OUT, CMD) if t in have]))
    pose, cout, cmd = [], [], []
    while r.has_next():
        t, b, ts = r.read_next()
        ts *= 1e-9                                   # recording time = the script's wall clock
        if t == POSE_TOPIC:
            m = deserialize_message(b, PoseStamped)
            q = m.pose.orientation
            pose.append((ts, m.pose.position.x, m.pose.position.y,
                         math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))
        else:
            m = deserialize_message(b, TwistStamped)
            (cout if t == CMD_OUT else cmd).append((ts, m.twist.linear.x, m.twist.angular.z))
    f = lambda a, n: np.array(sorted(a)).reshape(-1, n)
    p = f(pose, 4)
    if len(p):
        p[:, 3] = np.unwrap(p[:, 3])
    return p, f(cout, 3), f(cmd, 3)


def to_frame(xy_th, pose0):
    """World (x, y, th) rows -> the frame of pose0 (x forward, y left)."""
    x0, y0, th0 = pose0
    c, s = math.cos(th0), math.sin(th0)
    dx, dy = xy_th[:, 0] - x0, xy_th[:, 1] - y0
    return np.column_stack([c * dx + s * dy, -s * dx + c * dy, xy_th[:, 2] - th0])


def analyse(d):
    rows = list(csv.DictReader(open(d / "commands.csv")))
    preds = pickle.load(open(d / "predictions.pkl", "rb"))
    bags = sorted(p for p in d.iterdir() if p.is_dir() and (p / "metadata.yaml").exists())
    if not bags:
        sys.exit(f"no bag in {d}")
    parts = [read_bag(b) for b in bags]
    P, CO, C = (np.concatenate([p[i] for p in parts]) for i in range(3))
    P = P[np.argsort(P[:, 0])]
    out = []
    for r in rows:
        idx = int(r["idx"])
        pr = preds[idx]
        vx, wz = float(r["vx"]), float(r["wz"])
        t0, t1, held = float(r["t_start"]), float(r["t_end"]), float(r["held_s"])
        res = {"idx": idx, "vx": vx, "wz": wz, "r_cmd": abs(vx / wz) if wz else math.inf,
               "outcome": r["outcome"], "held_s": held}
        # start of motion: first non-zero applied command after the first /cmd_vel of the command
        cw = C[(C[:, 0] >= t0 - 0.05) & (C[:, 0] <= t1)]
        c0 = cw[0, 0] if len(cw) else t0
        co = CO[(CO[:, 0] >= c0) & (CO[:, 0] <= t1 + 1.0)]
        mov = co[(np.abs(co[:, 1]) > 1e-3) | (np.abs(co[:, 2]) > 1e-3)]
        ta = mov[0, 0] - 0.1 if len(mov) else c0      # applied step k covers [ta + k dt, ...)
        res["lag"] = ta + 0.1 - c0
        prof = pr["profile"]
        dt = pr["dt"]
        if len(co):
            k = np.round((co[:, 0] - ta) / dt).astype(int) - 1
            held_steps = int(round(held / dt))
            sel = k < held_steps          # a cancelled command ramps down earlier than simulated
            # timestamps jitter by up to a step at the ramps: the closest of steps k-1, k, k+1
            err = np.full((len(co), 2), np.inf)
            for sh in (-1, 0, 1):
                kk = np.clip(k + sh, -1, len(prof) - 1)
                sim = np.where(kk[:, None] >= 0, prof[np.clip(kk, 0, None)], 0.0)
                err = np.minimum(err, np.abs(co[:, 1:3] - sim))
            res["ramp_err_vx"] = float(err[sel, 0].max()) if sel.any() else np.nan
            res["ramp_err_wz"] = float(err[sel, 1].max()) if sel.any() else np.nan
        # measured path from the command's start pose, in its frame
        win = P[(P[:, 0] >= t0) & (P[:, 0] <= t1 + 0.5)]
        meas = to_frame(win[:, 1:4], pr["pose0"])
        tm = win[:, 0] - ta
        res["meas"] = (tm, meas)
        # steady part of the hold: both ramps done
        ramp = max(abs(vx) / RAMP_AX, abs(wz) / pr.get("ramp_az", RAMP_AZ))
        s0, s1 = ramp + 0.3, min(held, pr["profile"].shape[0] * dt)
        st = (tm >= s0) & (tm <= s1)
        if st.sum() >= 20 and s1 - s0 >= 0.8:
            w = np.polyfit(tm[st], meas[st, 2], 1)[0]
            dxy = np.diff(win[st, 1:3], axis=0)
            th = win[st, 3][:-1]
            v = np.sum(dxy[:, 0] * np.cos(th) + dxy[:, 1] * np.sin(th)) / (tm[st][-1] - tm[st][0])
            res.update(v=v, w=w, speed_gain=v / vx, yaw_gain=w / wz if wz else np.nan,
                       r_real=abs(v / w) if abs(w) > 1e-3 else math.inf)
        # predicted paths vs measured
        res["pred"] = {}
        for nm, path in zip(pr["names"], pr["paths"]):
            pf = to_frame(path, pr["pose0"])
            tp = np.arange(len(pf)) * dt
            res["pred"][nm] = (tp, pf)
            for lab, tq in (("err25", 2.5), ("err_end", None)):
                if tq is None:
                    if r["outcome"] != "done":
                        continue
                    a, b = meas[-1], pf[-1]
                else:
                    if tm[-1] < tq:
                        continue
                    a = np.array([np.interp(tq, tm, meas[:, i]) for i in range(3)])
                    b = np.array([np.interp(tq, tp, pf[:, i]) for i in range(3)])
                res[f"{lab}_{nm}"] = float(np.hypot(*(a[:2] - b[:2])))
                if tq is None:
                    res[f"yaw_err_end_{nm}"] = float(np.degrees(math.remainder(a[2] - b[2], math.tau)))
        res["min_clr"] = float(r["min_clearance"])
        res["min_pred_clr"] = min(float(r[f"pred_clr_{nm}"]) for nm in pr["names"])
        out.append(res)
    return out


def main():
    d = Path(sys.argv[1]).expanduser()
    res = analyse(d)
    a = d / "analysis"
    a.mkdir(exist_ok=True)
    cols = ["idx", "vx", "wz", "r_cmd", "outcome", "held_s", "lag", "ramp_err_vx", "ramp_err_wz",
            "v", "w", "speed_gain", "yaw_gain", "r_real",
            *[f"{p}_{n}" for p in ("err25", "err_end", "yaw_err_end") for n in ("kinematics", "wide_turn", "straight", "nn")],
            "min_clr", "min_pred_clr"]
    with open(a / "summary.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in res:
            w.writerow(["" if r.get(c) is None or (isinstance(r.get(c), float) and math.isnan(r[c]))
                        else (f"{r[c]:.4f}" if isinstance(r[c], float) else r[c]) for c in cols])
    fmt = lambda v, f="{:.2f}": "-" if v is None or (isinstance(v, float) and (math.isnan(v) or math.isinf(v))) else f.format(v)
    print(f"{'cmd vx/wz':>13} {'r_cmd':>5} {'r_real':>6} {'yaw_g':>5} {'spd_g':>5} {'lag':>4}  "
          f"{'err2.5 s kin/wide/str/nn (m)':>30}  {'end kin/wide/str/nn (m)':>26}  {'clr meas/pred':>13}  outcome")
    for r in res:
        e25 = "/".join(fmt(r.get(f"err25_{n}")) for n in ("kinematics", "wide_turn", "straight", "nn"))
        ee = "/".join(fmt(r.get(f"err_end_{n}")) for n in ("kinematics", "wide_turn", "straight", "nn"))
        print(f"{r['vx']:+.2f}/{r['wz']:+.2f} {fmt(r['r_cmd']):>5} {fmt(r.get('r_real')):>6} "
              f"{fmt(r.get('yaw_gain')):>5} {fmt(r.get('speed_gain')):>5} {fmt(r['lag']):>4}  {e25:>30}  {ee:>26}  "
              f"{r['min_clr']:.2f}/{r['min_pred_clr']:.2f}  {r['outcome']}")
    re = [(r.get("ramp_err_vx"), r.get("ramp_err_wz")) for r in res if r.get("ramp_err_vx") is not None]
    if re:
        print(f"\nrate limiter model vs cmd_vel_out (±1 step): worst {max(a for a, _ in re):.3f} m/s, "
              f"{max(b for _, b in re):.3f} rad/s; lag /cmd_vel -> applied median "
              f"{np.median([r['lag'] for r in res]):.2f} s")
    yg = np.array([r["yaw_gain"] for r in res if "yaw_gain" in r])
    if len(yg):
        print(f"\nyaw gain (measured / commanded yaw rate, steady hold): median {np.median(yg):.2f}, "
              f"range {yg.min():.2f}-{yg.max():.2f}  (wide-turn check assumes 0.25, kinematics 1.0)")
    unsafe = [r for r in res if r["min_clr"] < r["min_pred_clr"] - 0.1]
    if unsafe:
        print("measured clearance > 0.1 m below every prediction: " +
              ", ".join(f"{r['vx']:+.2f}/{r['wz']:+.2f}" for r in unsafe))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    n = len(res)
    nc = min(5, n)
    nr = math.ceil(n / nc)
    fig, axes = plt.subplots(nr, nc, figsize=(3.2 * nc, 3.2 * nr), squeeze=False)
    for ax, r in zip(axes.ravel(), res):
        for nm, (tp, pf) in r["pred"].items():
            ax.plot(pf[:, 0], pf[:, 1], color=COLORS[nm], lw=1.5, label=nm.replace("_", " "))
        tm, meas = r["meas"]
        ax.plot(meas[:, 0], meas[:, 1], color=COLORS["measured"], lw=2, label="measured")
        ax.plot(0, 0, marker=(3, 0, -90), color=COLORS["measured"], ms=9)
        ax.set_title(f"vx {r['vx']:+.2f}, wz {r['wz']:+.2f}" + ("" if r["outcome"] == "done" else f"\n{r['outcome']}"),
                     fontsize=9, loc="left")
        ax.set_aspect("equal", "datalim")
        ax.grid(color="#e6e6e6", lw=0.6)
        ax.tick_params(labelsize=7)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
    for ax in axes.ravel()[n:]:
        ax.axis("off")
    axes.ravel()[0].legend(fontsize=7, frameon=False)
    fig.suptitle("Measured vs predicted paths, start frame (m; x forward, y left)", fontsize=11, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(a / "paths.png", dpi=120)

    g = [r for r in res if "yaw_gain" in r]
    if g:
        fig, ax = plt.subplots(figsize=(6.5, 4))
        speeds = sorted({abs(r["vx"]) for r in g})
        pal = ["#257de0", "#f47230", "#00b894", "#f2a600", "#6a4ce2"]
        for i, s in enumerate(speeds):
            for gear, mk in ((1, "o"), (-1, "s")):
                pts = [(abs(r["wz"]), r["yaw_gain"]) for r in g if abs(r["vx"]) == s and np.sign(r["vx"]) == gear]
                if pts:
                    ax.plot(*zip(*pts), mk, color=pal[i % len(pal)], ms=8, ls="none",
                            label=f"|vx| {s:.2f} {'fwd' if gear > 0 else 'rev'}")
        ax.axhline(0.25, color="#9c9c9c", ls="--", lw=1)
        ax.text(ax.get_xlim()[1], 0.25, " wide-turn check 0.25", va="bottom", ha="right", fontsize=8, color="#555")
        ax.set_xlabel("commanded |wz| (rad/s)")
        ax.set_ylabel("yaw gain (measured / commanded)")
        ax.set_ylim(0, None)
        ax.grid(color="#e6e6e6", lw=0.6)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        ax.legend(fontsize=8, frameon=False)
        fig.tight_layout()
        fig.savefig(a / "gains.png", dpi=120)
    print(f"\n-> {a}/summary.csv, paths.png" + (", gains.png" if g else ""))


if __name__ == "__main__":
    main()
