#!/usr/bin/env python3
"""Tables (mean +- s.e. over seeds per strategy and budget) and the convergence plot of a
replay.py result:  summarize.py RESULTS.json PLOT.png   (system python: numpy, matplotlib)"""
import json, sys, numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
R = json.load(open(sys.argv[1]))
NAMES = {"gp0": "GP only", "lm0": "Lawnmower only", "rand2": "GP + random (2:1)", "knn2": "GP + NN-distance (2:1)",
         "cos2": "GP + cosine (2:1)", "ens2": "GP + ensemble (2:1)", "dyn0": "Dynamics only (NN-distance)",
         "rand1": "GP + random (1:1)", "rand3": "GP + random (3:1)"}
COL = {"gp0": "#257de0", "lm0": "#f47230", "rand2": "#00b894", "knn2": "#f2a600", "cos2": "#ee7fac",
       "ens2": "#008a17", "dyn0": "#6a4ce2"}
METRICS = ["slope_pos25", "slope_w_rmse", "slope_v_rmse", "flat_pos25", "flat_w_rmse"]


def curves(strat):
    runs = [v for k, v in R.items() if k.startswith(strat + "_s")]
    if not runs:
        return None
    cks = sorted({r["ck"] for run in runs for r in run})
    out = {}
    for m in METRICS + ["dyn_share"]:
        a = np.array([[next((r[m] for r in run if r["ck"] == c), np.nan) for c in cks] for run in runs])
        out[m] = (np.nanmean(a, 0), np.nanstd(a, 0) / np.sqrt(len(runs)), a)
    return cks, out, len(runs)


kin = R["kinematics"]
print(f"kinematics: slope pos25 {kin['slope']['pos25']:.3f} m, w {kin['slope']['w_rmse']:.3f}; "
      f"flat pos25 {kin['flat']['pos25']:.3f} m, w {kin['flat']['w_rmse']:.3f}")
alls = [v for k, v in R.items() if k.startswith("all_s")]
if alls:
    print("all data: slope pos25 %.3f m, flat pos25 %.3f m" % (np.mean([a["slope"]["pos25"] for a in alls]),
                                                               np.mean([a["flat"]["pos25"] for a in alls])))
for m in METRICS:
    print(f"\n{m}  (mean over seeds +- s.e.; columns = minutes of driving)")
    hdr = None
    for s, nm in NAMES.items():
        c = curves(s)
        if c is None:
            continue
        cks, out, n = c
        if hdr is None:
            hdr = cks; print(f"{'':32s}" + "".join(f"{x:>13d}" for x in cks) + "   mean(4-20)")
        mu, se, a = out[m]
        sel = [i for i, x in enumerate(cks) if x >= 4]
        print(f"{nm + f' (n={n})':32s}" + "".join(f"{v:7.3f}±{e:.3f}" for v, e in zip(mu, se)) +
              f"   {np.nanmean(mu[sel]):.3f}")

fig, axes = plt.subplots(1, 2, figsize=(12, 4.6))
for ax, m, title, ref in ((axes[0], "slope_pos25", "Sloped MPPI driving (12/03, 11/30) — held out", kin["slope"]["pos25"]),
                          (axes[1], "flat_pos25", "Flat diverse commands (arc tests 10/09c) — held out", kin["flat"]["pos25"])):
    for s, col in COL.items():
        c = curves(s)
        if c is None:
            continue
        cks, out, n = c
        mu, se, _ = out[m]
        ax.plot(cks, mu, color=col, lw=2, marker="o", ms=4, label=NAMES[s])
        ax.fill_between(cks, mu - se, mu + se, color=col, alpha=0.12, lw=0)
    ax.axhline(ref, color="#9c9c9c", lw=1, ls="--")
    ax.text(cks[-1], ref, " kinematics", va="bottom", ha="right", color="#555", fontsize=9)
    ax.set_title(title, fontsize=11, loc="left")
    ax.set_xlabel("minutes of driving data")
    ax.set_ylabel("2.5 s prediction: end-position error (m)")
    ax.grid(color="#e6e6e6", lw=0.8); ax.set_axisbelow(True)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    ax.set_ylim(0, None)
axes[0].legend(frameon=False, fontsize=9)
fig.tight_layout()
fig.savefig(sys.argv[2], dpi=130)
print("\nplot:", sys.argv[2])
