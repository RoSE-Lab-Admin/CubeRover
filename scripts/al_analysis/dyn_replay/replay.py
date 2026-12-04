#!/usr/bin/env python3
"""Offline replay benchmark (12/04): does adding dynamics-exploration chunks to GP exploration make
the plain dynamics MLP converge faster / lower? Pool-based: a strategy only chooses WHICH recorded
data is added, in which order; the ground truth is always the recorded OptiTrack motion.

Pool: the GP stream (GP_STREAM trials in recorded order), the lawnmower stream (LM_STREAM) and
5 s dynamics chunks cut from the October /FitRosey_V1 data (V1_POOL, corrected with
v1_calib.json; flat floor). Strategies: gp / lm only; gp + k chunks per gp trial chosen by
rand (uniform command target, nearest chunk), knn (largest mean distance to the data so far in
the MLP's normalized 5-step input space), cos (lowest mean max-cosine similarity), ens (5-member
bootstrap ensemble disagreement); dyn = knn chunks only; all = everything at once.
At every CHECKPOINTS minute of driving data a fresh 2x128 MLP is trained exactly like
dynamics_retrain (one-step teacher-forced targets, AdamW 1e-3, 300 epochs, patience 40,
20 % of the units held out for early stopping) and scored on held-out sloped MPPI driving
(SLOPED_TEST) and flat diverse commands (V1_TEST): speed / yaw-rate RMSE and the position error
after 2.5 s (open-loop with the recorded commands). 5 seeds.

Needs CACHE/bl/<GP_STREAM, LM_STREAM, SLOPED_TEST>.pkl and CACHE/raw/<V1_POOL, V1_TEST>.pkl
(extract.py). cuda_end python (torch, GPU ~1-1.5 h for the full plan):
    ~/cuda_end/bin/python scripts/al_analysis/dyn_replay/replay.py OUT.json [--quick]
Re-running with the same OUT.json skips finished strategy/seed runs. Then summarize.py.
12/04 result: CACHE/results_1204.json / .png.
"""
import sys, json, time, pickle
from pathlib import Path
import numpy as np, torch, torch.nn as nn

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import CACHE, V1_CALIB  # noqa: E402
DT, L, H = 0.1, 4, 25
FMEAN = np.array([0.00372449, -0.03188930], np.float32)   # live linear_model.fmean/fstd
FSTD = np.array([0.19342424, 0.31374899], np.float32)
VMAX, WMAX = 0.2, 0.63
CHUNK = 50            # 5 s dynamics-exploration trajectory
dev = torch.device("cuda" if torch.cuda.is_available() else "cpu")
QUICK = "--quick" in sys.argv
CHECKPOINTS = [2, 4, 8] if QUICK else [2, 4, 6, 8, 10, 13, 16, 20]
SEEDS = [0] if QUICK else [0, 1, 2, 3, 4]
MAX_EPOCHS, PATIENCE = (40, 10) if QUICK else (300, 40)

V1_POOL = ["arc_tests_1009", "arc_tests_1009b", "model_eval_1013", "model_eval_1016",
           "rosbags_10_14_26_kinematics_baseline", "rosbags_10_16_26_nn_hist4_symmetry"]
V1_TEST = ["arc_tests_1009c"]
GP_STREAM, LM_STREAM = "rosbags_12_02_26_kinematics_gp", "rosbags_12_02_26_kinematics_lm"
SLOPED_TEST = ["rosbags_12_03_26_unaware_of_terrain_nn_gp", "rosbags_12_03_26_unaware_of_terrain_nn_gp_v2",
               "rosbags_11_30_26_kinematics_gp"]


# ── data ──────────────────────────────────────────────────────────────────────
def recompute(d):
    x, y, yaw = d[:, 0], d[:, 1], d[:, 2]
    dx = np.r_[0, np.diff(x)]; dy = np.r_[0, np.diff(y)]; dyaw = np.r_[0, np.diff(yaw)]
    yp = np.r_[yaw[0], yaw[:-1]]
    d[:, 5] = np.cos(yp) * dx + np.sin(yp) * dy
    d[:, 6] = -np.sin(yp) * dx + np.cos(yp) * dy
    d[:, 7], d[:, 8], d[:, 9] = dyaw, dx, dy


def v1_correct(d, psi, r):
    d = d.astype(np.float64).copy()
    c, s = np.cos(d[:, 2]), np.sin(d[:, 2])
    d[:, 0], d[:, 1] = d[:, 0] + c * r[0] - s * r[1], d[:, 1] + s * r[0] + c * r[1]
    d[:, 2] = d[:, 2] - psi
    recompute(d)
    return d.astype(np.float32)


def samples(d):
    """one-step samples of a segment, exactly dynamics_retrain's teacher-forced targets:
    X = normalized [vx, wz] of steps i-L..i, Y = motion over step i minus kinematics."""
    n = len(d) - 1 - L
    if n <= 0:
        return None
    cmd = (d[:, 3:5] - FMEAN) / FSTD
    idx = np.arange(L, len(d) - 1)
    X = np.concatenate([cmd[idx - L + j] for j in range(L + 1)], 1)
    Y = np.column_stack([d[idx + 1, 5] - d[idx, 3] * DT, d[idx + 1, 7] - d[idx, 4] * DT])
    return dict(X=X.astype(np.float32), Y=Y.astype(np.float32), cmd=d[idx, 3:5].copy(),
                seg=d, idx=idx)


def load(folder, kind, calib):
    if kind == "v1":
        raw = pickle.load(open(CACHE / "raw" / f"{folder}.pkl", "rb"))
        return {b: [v1_correct(s, calib["psi"], calib["r"]) for s in segs] for b, segs in raw.items()}
    return pickle.load(open(CACHE / "bl" / f"{folder}.pkl", "rb"))


def bag_key(b):
    import re
    m = re.search(r"(\d+)$", b)
    return int(m.group(1)) if m else 0


def stream_units(folder, calib):
    units = []
    for b, segs in sorted(load(folder, "pass", calib).items(), key=lambda kv: bag_key(kv[0])):
        ss = [samples(s) for s in segs]
        ss = [s for s in ss if s is not None]
        if ss:
            units.append(dict(name=f"{folder}/{b}", X=np.concatenate([s["X"] for s in ss]),
                              Y=np.concatenate([s["Y"] for s in ss])))
    return units


def chunk_units(folders, calib):
    units = []
    for f in folders:
        for b, segs in load(f, "v1", calib).items():
            for si, s in enumerate(segs):
                sm = samples(s)
                if sm is None:
                    continue
                for a in range(0, len(sm["X"]), CHUNK):
                    e = min(a + CHUNK, len(sm["X"]))
                    if e - a < 20:
                        continue
                    units.append(dict(name=f"{f}/{b}/{si}/{a}", X=sm["X"][a:e], Y=sm["Y"][a:e],
                                      mcmd=sm["cmd"][a:e].mean(0)))
    return units


def test_set(folders, kind, calib):
    out = []
    for f in folders:
        for b, segs in load(f, kind, calib).items():
            for s in segs:
                sm = samples(s)
                if sm is not None and len(sm["X"]) > H + 1:
                    out.append(sm)
    return out


# ── model / training (dynamics_retrain's MLP, 2 x 128) ────────────────────────
class MLP(nn.Module):
    def __init__(self, hidden=128):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(2 * (L + 1), hidden), nn.LayerNorm(hidden), nn.ReLU(),
                                 nn.Linear(hidden, hidden), nn.LayerNorm(hidden), nn.ReLU(),
                                 nn.Linear(hidden, 2))

    def forward(self, x):
        return self.net(x)


def train(units, seed, epochs=None, init=None, val_frac=0.2, bootstrap=False):
    rng = np.random.default_rng(seed)
    torch.manual_seed(seed)
    n = len(units)
    order = rng.permutation(n)
    if bootstrap:
        tr = list(rng.integers(0, n, n)); va = []
    elif n >= 5:
        nv = max(1, int(n * val_frac)); va = list(order[:nv]); tr = list(order[nv:])
    else:
        tr, va = list(range(n)), []
    cat = lambda ids, k: torch.from_numpy(np.concatenate([units[i][k] for i in ids])).to(dev)
    Xt, Yt = cat(tr, "X"), cat(tr, "Y")
    Xv, Yv = (cat(va, "X"), cat(va, "Y")) if va else (None, None)
    m = MLP().to(dev)
    if init is not None:
        m.load_state_dict(init)
    ep_max = epochs or MAX_EPOCHS
    opt = torch.optim.AdamW(m.parameters(), lr=1e-3, weight_decay=1e-4)
    sch = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=ep_max)
    best, best_state, bad = float("inf"), None, 0
    B = 256
    for ep in range(ep_max):
        m.train()
        perm = torch.randperm(len(Xt), device=dev)
        for k in range(0, len(Xt) - B + 1 if len(Xt) >= B else 1, B):
            i = perm[k:k + B]
            loss = ((m(Xt[i]) - Yt[i]) ** 2).sum(-1).mean()
            opt.zero_grad(); loss.backward(); nn.utils.clip_grad_norm_(m.parameters(), 1.0); opt.step()
        sch.step()
        if Xv is None or epochs is not None:
            continue
        m.eval()
        with torch.no_grad():
            v = ((m(Xv) - Yv) ** 2).sum(-1).mean().item()
        if v < best:
            best, bad = v, 0
            best_state = {k: t.detach().clone() for k, t in m.state_dict().items()}
        else:
            bad += 1
            if bad >= PATIENCE:
                break
    if best_state is not None:
        m.load_state_dict(best_state)
    return m.eval()


def predict(m, X):
    with torch.no_grad():
        return torch.cat([m(torch.from_numpy(X[i:i + 65536]).to(dev)) for i in range(0, len(X), 65536)]).cpu().numpy()


# ── evaluation ────────────────────────────────────────────────────────────────
def evaluate(m, tests):
    ef, ew, pos, yaw = [], [], [], []
    for t in tests:
        P = predict(m, t["X"]) if m is not None else np.zeros_like(t["Y"])
        ef.append(P[:, 0] - t["Y"][:, 0]); ew.append(P[:, 1] - t["Y"][:, 1])
        d, idx = t["seg"], t["idx"]
        pf = d[idx, 3] * DT + P[:, 0]; py = d[idx, 4] * DT + P[:, 1]
        starts = np.arange(0, len(idx) - H, 10)
        if len(starts) == 0:
            continue
        x = d[idx[starts], 0].astype(np.float64); y = d[idx[starts], 1].astype(np.float64)
        th = d[idx[starts], 2].astype(np.float64)
        for k in range(H):
            x = x + pf[starts + k] * np.cos(th); y = y + pf[starts + k] * np.sin(th); th = th + py[starts + k]
        end = idx[starts] + H
        pos.append(np.hypot(x - d[end, 0], y - d[end, 1]))
        yaw.append(np.abs(th - d[end, 2]))
    ef, ew, pos, yaw = map(np.concatenate, (ef, ew, pos, yaw))
    return dict(v_rmse=float(np.sqrt(np.mean(ef ** 2)) / DT), w_rmse=float(np.sqrt(np.mean(ew ** 2)) / DT),
                pos25=float(np.mean(pos)), yaw25_deg=float(np.degrees(np.mean(yaw))))


# ── selection ─────────────────────────────────────────────────────────────────
class Pool:
    def __init__(self, chunks):
        self.c = chunks
        self.X = torch.from_numpy(np.concatenate([c["X"] for c in chunks])).to(dev)
        self.owner = torch.from_numpy(np.concatenate([np.full(len(c["X"]), i) for i, c in enumerate(chunks)])).to(dev)
        self.cnt = torch.bincount(self.owner).float()
        self.used = torch.zeros(len(chunks), dtype=torch.bool, device=dev)
        self.mcmd = np.array([c["mcmd"] for c in chunks]) / [VMAX, WMAX]
        self.nn = torch.full((len(self.X),), float("inf"), device=dev)     # nearest distance to dataset
        self.cos = torch.full((len(self.X),), -1.0, device=dev)            # max cosine sim to dataset
        self.Xn = self.X / self.X.norm(dim=1, keepdim=True).clamp_min(1e-6)

    def add(self, X):
        """the dataset grew by X: update every pool sample's novelty"""
        Xd = torch.from_numpy(X).to(dev)
        Xdn = Xd / Xd.norm(dim=1, keepdim=True).clamp_min(1e-6)
        for a in range(0, len(self.X), 20000):
            sl = slice(a, a + 20000)
            self.nn[sl] = torch.minimum(self.nn[sl], torch.cdist(self.X[sl], Xd).min(1).values)
            self.cos[sl] = torch.maximum(self.cos[sl], (self.Xn[sl] @ Xdn.T).max(1).values)

    def per_chunk(self, v):
        return torch.zeros(len(self.c), device=dev).index_add_(0, self.owner, v) / self.cnt

    def pick(self, score, higher=True):
        s = score.clone()
        s[self.used] = -float("inf") if higher else float("inf")
        i = int(torch.argmax(s) if higher else torch.argmin(s))
        self.used[i] = True
        return i

    def pick_random(self, rng):
        tgt = rng.uniform(-1, 1, 2)
        d = np.hypot(*(self.mcmd - tgt).T)
        d[self.used.cpu().numpy()] = np.inf
        i = int(np.argmin(d)); self.used[i] = True
        return i


def ens_scores(pool, data, seed, prev):
    """5 bootstrap members (warm-started from the previous round's), per-chunk mean predictive
    variance, each output scaled by the target std of the data so far"""
    ys = np.concatenate([u["Y"] for u in data]).std(0) + 1e-9
    members, preds = [], []
    for k in range(5):
        m = train(data, seed * 100 + k + len(data) * 7, epochs=40 if prev is None else 15,
                  init=None if prev is None else prev[k], bootstrap=True)
        members.append({n: t.detach().clone() for n, t in m.state_dict().items()})
        with torch.no_grad():
            preds.append(torch.cat([m(pool.X[a:a + 65536]) for a in range(0, len(pool.X), 65536)]))
    P = torch.stack(preds) / torch.as_tensor(ys, device=dev)
    return pool.per_chunk(P.var(0).sum(1)), members


# ── strategies ────────────────────────────────────────────────────────────────
def run(strategy, ratio, seed, gp, lm, chunks, tests, log):
    rng = np.random.default_rng(seed)
    pool = Pool(chunks)
    data, minutes, ck, res = [], 0.0, 0, []
    gi = iter(gp if strategy != "lm" else lm)
    members = None

    def add(u):
        nonlocal minutes, ck
        data.append(u); pool.add(u["X"]); minutes += len(u["X"]) * DT / 60
        while ck < len(CHECKPOINTS) and minutes >= CHECKPOINTS[ck]:
            t0 = time.time()
            m = train(data, seed)
            r = {"min": round(minutes, 2), "ck": CHECKPOINTS[ck], "n_units": len(data),
                 "dyn_share": round(sum(len(x["X"]) for x in data if "mcmd" in x) / sum(len(x["X"]) for x in data), 3)}
            for tn, ts in tests.items():
                r.update({f"{tn}_{k}": v for k, v in evaluate(m, ts).items()})
            res.append(r); ck += 1
            log(f"  {strategy}{ratio} s{seed} {r['ck']:>2} min: " +
                "  ".join(f"{k}={v:.4f}" for k, v in r.items() if isinstance(v, float) and k != "min") +
                f"  ({time.time() - t0:.0f}s)")

    while ck < len(CHECKPOINTS):
        if strategy != "dyn":
            u = next(gi, None)
            if u is None:
                log(f"  {strategy}: stream exhausted at {minutes:.1f} min"); break
            add(u)
        if strategy in ("gp", "lm"):
            continue
        k = ratio if strategy != "dyn" else 1
        if strategy == "ens":
            sc, members = ens_scores(pool, data, seed, members)
        for _ in range(k):
            if ck >= len(CHECKPOINTS):
                break
            if strategy == "rand":
                i = pool.pick_random(rng)
            elif strategy in ("knn", "dyn"):
                i = pool.pick(pool.per_chunk(pool.nn), higher=True) if data else pool.pick_random(rng)
            elif strategy == "cos":
                i = pool.pick(pool.per_chunk(pool.cos), higher=False)
            elif strategy == "ens":
                i = pool.pick(sc, higher=True)
            add(chunks[i])
    return res


def main():
    out = Path(sys.argv[1])
    c = json.load(open(V1_CALIB))
    calib = {"psi": c["psi_rad"], "r": np.array(c["r_m"])}
    logf = open(out.with_suffix(".log"), "a")

    def log(s):
        print(s, flush=True); logf.write(s + "\n"); logf.flush()
    gp, lm = stream_units(GP_STREAM, calib), stream_units(LM_STREAM, calib)
    chunks = chunk_units(V1_POOL, calib)
    tests = {"slope": test_set(SLOPED_TEST, "pass", calib), "flat": test_set(V1_TEST, "v1", calib)}
    mins = lambda us: sum(len(u["X"]) for u in us) * DT / 60
    log(f"GP stream {len(gp)} trials {mins(gp):.1f} min; LM {len(lm)} trials {mins(lm):.1f} min; "
        f"dynamics pool {len(chunks)} chunks {mins(chunks):.1f} min; test slope "
        f"{sum(len(t['X']) for t in tests['slope']) * DT / 60:.1f} min, flat "
        f"{sum(len(t['X']) for t in tests['flat']) * DT / 60:.1f} min")
    results = json.load(open(out)) if out.exists() else {}
    results["kinematics"] = {t: evaluate(None, ts) for t, ts in tests.items()}
    log(f"kinematics: {results['kinematics']}")
    plan = [("gp", 0), ("lm", 0), ("rand", 2), ("knn", 2), ("cos", 2), ("ens", 2), ("dyn", 0),
            ("rand", 1), ("rand", 3)]
    if QUICK:
        plan = [("gp", 0), ("rand", 2), ("knn", 2), ("cos", 2), ("ens", 2), ("dyn", 0)]
    for strat, ratio in plan:
        for seed in SEEDS:
            key = f"{strat}{ratio}_s{seed}"
            if key in results:
                continue
            t0 = time.time()
            results[key] = run(strat, ratio, seed, gp, lm, chunks, tests, log)
            log(f"{key} done in {time.time() - t0:.0f}s")
            json.dump(results, open(out, "w"), indent=1)
    for seed in SEEDS:
        key = f"all_s{seed}"
        if key not in results:
            m = train(gp + lm + chunks, seed)
            results[key] = {t: evaluate(m, ts) for t, ts in tests.items()}
            log(f"{key}: {results[key]}")
            json.dump(results, open(out, "w"), indent=1)


if __name__ == "__main__":
    main()
