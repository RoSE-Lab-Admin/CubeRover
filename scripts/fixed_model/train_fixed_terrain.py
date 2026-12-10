#!/usr/bin/env python3
"""Train ONE fixed terrain MLP (dynamics_retrain's mlp128 terrain model, same code path as a
from-scratch retrain) on many trial folders at once -- the 12/09 "well-learned" model for the
Nav2 / MPPI tight-turn tests (no retraining during those runs).

Data (12/09): every run since 11/25 + the 12/09 turn / ramp tests + the 12/09 turn-data session
(round 1 + extras); held out: rosbags_12_06_26_test_set (normal Nav2 driving) and the turn-data
session's round 2 (bag_175940: tight turns). Motor-fault stretches of the 12/09 turn tests
(CHECK_VELOCITY: motors off while cmd_vel_out keeps going -> "commanded but stuck" samples that
dynamics_retrain would keep) are cut out of filtered copies of those bags first.

    PYTHONPATH=~/CubeRover_waypoint/src/nav2_stack:$PYTHONPATH ~/cuda_end/bin/python \
        scripts/fixed_model/train_fixed_terrain.py --out ~/AL_scripts/fixed_models/terrain_1209
(ROS sourced; GPU, capped at --gpu-mem-frac of the card: a live Nav2 controller may hold ~2 GB.)
Writes OUT/mlp128_terrain_fixed.pt, OUT/train.log (stdout), OUT/split.json, OUT/cache/ (segments).
"""
import argparse
import json
import pickle
import random
import sys
import time
from pathlib import Path

import numpy as np
import torch

AL = Path.home() / "AL_scripts"
REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "scripts" / "dyn_test"))

TRAIN_GLOBS = ["rosbags_11_2[5-9]_26_*", "rosbags_11_30_26_*", "rosbags_12_0[1-9]_26_*", "dyn_test_12_06_*"]
EXCLUDE = {"rosbags_12_06_26_test_set"}                       # held out
TURN_SESSIONS = ["turn_test_12_09_1639", "turn_test_12_09_1648", "ramp_test_021_12_09_1727",
                 "ramp_test_04_12_09_1734", "turn_data_12_09_1756"]
HELD_OUT_BAGS = {("turn_data_12_09_1756", "bag_175940")}       # turn-data round 2
# commands driven while the motors were off from the start (12/09 session 1: after cmd 8's fault)
MOTORS_OFF = {"turn_test_12_09_1639": {9, 10, 11, 12}}
# 12/10 model: + the 12/09 Nav2 maneuver tests (bags in runs/; vx 0.2, wz up to 1.0); two bags with a
# motor at PWM 0 while commanded (0.5 s / 2.5 s) left out. --no-maneuvers = the 12/09 data set.
MANEUVER_SESSIONS = ["maneuvers_12_09_1916", "maneuvers_r2_12_09_2123", "maneuvers_uturn_12_09_2230"]
MANEUVER_BAD = {("maneuvers_12_09_1916", "09_B_turn90_R2"), ("maneuvers_12_09_1916", "30_B_lane_R2")}


def trial_bags(folder: Path):
    return sorted(b for b in folder.iterdir()
                  if b.is_dir() and (b / "metadata.yaml").exists()
                  and (b.name == "initial_bag" or b.name.startswith(("bag_", "dyn_"))))


def session_bags(folder: Path):
    return sorted(b for b in folder.iterdir() if b.is_dir() and b.name.startswith("bag")
                  and (b / "metadata.yaml").exists())


def fault_windows(folder: Path):
    """(t0, t1) recording-time windows to cut: from 0.5 s before a motor dropout (PWM -> 0) to 1 s
    after the command ended; whole commands for MOTORS_OFF."""
    import csv
    import analyze_ramp as ar
    cmds = {int(c["idx"]): c for c in csv.DictReader(open(folder / "commands.csv"))}
    off = MOTORS_OFF.get(folder.name, set())
    wins = []
    for r in ar.analyse(folder, set()):
        c = cmds[r["idx"]]
        t0, t1 = float(c["t_start"]), float(c["t_end"])
        if r["idx"] in off:
            wins.append((t0 - 0.5, t1 + 1.0))
        elif r["dropped"]:
            wins.append((t0 + r["drop"] - 0.5, t1 + 1.0))
    return wins


def filtered_copy(bag: Path, wins, dst: Path):
    """Copy of bag without any message recorded inside wins."""
    import rosbag2_py
    if (dst / "metadata.yaml").exists():
        return dst
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=""), rosbag2_py.ConverterOptions("", ""))
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(dst), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    for t in r.get_all_topics_and_types():
        w.create_topic(t)
    n_cut = 0
    while r.has_next():
        tp, raw, ts = r.read_next()
        if any(a <= ts * 1e-9 <= b for a, b in wins):
            n_cut += 1
            continue
        w.write(tp, raw, ts)
    del w
    print(f"  {bag.parent.name}/{bag.name}: {len(wins)} fault windows, {n_cut} messages cut -> {dst}", flush=True)
    return dst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--gpu-mem-frac", type=float, default=0.38)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-maneuvers", action="store_true", help="leave out MANEUVER_SESSIONS (12/09 data set)")
    ap.add_argument("--max-epochs", type=int, default=None, help="default: dynamics_retrain.MAX_EPOCHS")
    a = ap.parse_args()
    out = a.out.expanduser()
    (out / "cache").mkdir(parents=True, exist_ok=True)

    from nav2_stack import dynamics_retrain as dr
    from nav2_stack.autonomous_trials import parse_nav2_param_yaml
    from ament_index_python.packages import get_package_share_directory
    from rosbags.typesys import Stores, get_typestore
    random.seed(a.seed), np.random.seed(a.seed), torch.manual_seed(a.seed)
    if torch.cuda.is_available():
        torch.cuda.set_per_process_memory_fraction(a.gpu_mem_frac)
    if a.max_epochs:
        dr.MAX_EPOCHS = a.max_epochs
    parsed = parse_nav2_param_yaml((Path(get_package_share_directory("nav2_stack")) / "config"
                                    / "nav2_param2.yaml").read_text())
    dr.set_history(parsed["nn_history_steps"])
    dr.set_terrain(True)
    ts = get_typestore(Stores.ROS2_JAZZY)

    # ── bag lists ────────────────────────────────────────────────────────────
    folders = sorted({f for g in TRAIN_GLOBS for f in AL.glob(g) if f.is_dir()} - {AL / e for e in EXCLUDE})
    folders = [f for f in folders if not f.name.endswith(".zip")]
    train = []          # (bag path, outcome or None, folder name)
    for f in folders:
        outcomes = dr.read_outcomes(f)
        bags = trial_bags(f) or session_bags(f)
        train += [(b, outcomes.get(b.name), f.name) for b in bags]
    held = []
    for name in TURN_SESSIONS:
        f = AL / name
        wins = fault_windows(f)
        for b in session_bags(f):
            src = b if not wins else filtered_copy(b, wins, out / "filtered" / f"{name}_{b.name}")
            (held if (name, b.name) in HELD_OUT_BAGS else train).append((src, None, name))
    n_man = 0
    for name in ([] if a.no_maneuvers else MANEUVER_SESSIONS):
        for b in sorted((AL / name / "runs").iterdir()):
            if (b / "metadata.yaml").exists() and (name, b.name) not in MANEUVER_BAD:
                train.append((b, None, name))
                n_man += 1
    print(f"maneuver bags: {n_man}", flush=True)
    print(f"training folders: {len(folders)} runs + {len(TURN_SESSIONS)} turn sessions, {len(train)} bags; "
          f"held out: rosbags_12_06_26_test_set + {[str(h[0]) for h in held]}", flush=True)

    # ── segments (cached per bag) ────────────────────────────────────────────
    loaded = {}
    t_ext = time.time()
    for i, (b, outcome, fname) in enumerate(train):
        key = out / "cache" / (f"{fname}__{b.name}.pkl")
        if key.exists():
            segs, failed = pickle.load(open(key, "rb"))
        else:
            segs, failed = dr.extract_trajectory(b, ts, outcome, True)    # failure weighting, as live
            segs = segs or []
            pickle.dump((segs, failed), open(key, "wb"))
        loaded[b] = segs
        if (i + 1) % 100 == 0:
            print(f"  extracted {i + 1}/{len(train)} bags ({time.time() - t_ext:.0f} s)", flush=True)
    bags = [b for b, _, _ in train if loaded[b]]
    n_samples = sum(len(s["data"]) for b in bags for s in loaded[b])
    print(f"{len(bags)} bags with data, {n_samples} samples ({n_samples * dr.DT / 60:.0f} min)", flush=True)

    # validation split: 15 % of the bags (early stopping only; the real test is the held-out data)
    rng = np.random.default_rng(a.seed)
    idx = rng.permutation(len(bags))
    n_val = max(1, int(0.15 * len(bags)))
    val_bags, train_bags = [bags[i] for i in idx[:n_val]], [bags[i] for i in idx[n_val:]]
    json.dump({"train": [str(b) for b in train_bags], "val": [str(b) for b in val_bags],
               "held_out": ["rosbags_12_06_26_test_set"] + [str(h[0]) for h in held]},
              open(out / "split.json", "w"), indent=1)
    train_segs = [s for b in train_bags for s in loaded[b]]
    val_segs = [s for b in val_bags for s in loaded[b]]

    # ── terrain map from every training bag, then the MLP (as dynamics_retrain.retrain) ──
    t0 = time.time()
    tmap = dr.build_terrain_map(bags, [s for b in bags for s in loaded[b]])
    dr.ATT_CENTER[:] = tmap["calib"][:, 2]
    print(f"terrain map {time.time() - t0:.0f} s; training on {dr.DEVICE} ...", flush=True)
    norm = dr.Normalizer(parsed["fmean"], parsed["fstd"])
    t0 = time.time()
    model, val_loss = dr.train_mlp_ar_teacher(128, 2, train_segs, val_segs, norm, tmap=tmap)
    print(f"trained in {(time.time() - t0) / 60:.1f} min, val_loss {val_loss:.6f}", flush=True)

    model = model.cpu().eval()
    scripted = torch.jit.script(model)
    x = torch.randn(37, dr.model_dims()[0])
    p = torch.rand(37, 3) * torch.tensor([10.0, 10.0, 6.3]) - torch.tensor([5.0, 5.0, 3.1])
    with torch.no_grad():
        ref = torch.cat([model(x), model.attitude(p[:, 0], p[:, 1], p[:, 2])], 1)
        got = torch.cat([scripted(x), scripted.attitude(p[:, 0], p[:, 1], p[:, 2])], 1)
    assert (ref - got).abs().max().item() == 0.0, "scripted model diverges from eager"
    path = out / "mlp128_terrain_fixed.pt"
    scripted.save(str(path))
    print(f"exported {path}", flush=True)


if __name__ == "__main__":
    main()
