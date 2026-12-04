#!/usr/bin/env python3
"""Cache dynamics_retrain's 10 Hz segments of every bag in the given folders:
CACHE/bl/<folder>.pkl (normal pipeline: /FitRosey_passive corrected to the rover centre) or, with
--raw, CACHE/raw/<folder>.pkl (rigid-body pose uncorrected -- for the old /FitRosey_V1 bags, which
calib_v1.py / replay.py correct themselves). {bag name: [segment arrays, dynamics_retrain columns]}.
Existing cache files are kept (delete to redo).

Run with the cuda_end python, ROS sourced (dynamics_retrain imports ament_index):
    PYTHONPATH=~/CubeRover_waypoint/src/nav2_stack:$PYTHONPATH ~/cuda_end/bin/python \\
        scripts/al_analysis/dyn_replay/extract.py [--raw] FOLDER [FOLDER ...]
FOLDER: a name under ~/AL_scripts or a path.
"""
import contextlib
import io
import pickle
import sys

from nav2_stack import dynamics_retrain as dr
from rosbags.typesys import Stores, get_typestore

from common import CACHE, folder_path

RAW = "--raw" in sys.argv
if RAW:
    dr.to_base_link = lambda p: p          # keep the rigid-body pose
dr.set_history(4)
ts = get_typestore(Stores.ROS2_JAZZY)
out = CACHE / ("raw" if RAW else "bl")
out.mkdir(parents=True, exist_ok=True)
for name in (a for a in sys.argv[1:] if a != "--raw"):
    folder = folder_path(name)
    f = out / f"{folder.name}.pkl"
    if f.exists():
        print(f"{folder.name}: cached ({f})")
        continue
    res = {}
    for bag in sorted(p for p in folder.iterdir() if (p / "metadata.yaml").exists()):
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                segs, _ = dr.extract_trajectory(bag, ts)
        except Exception as e:
            print("  skip", bag.name, e)
            continue
        if segs:
            res[bag.name] = [s["data"] for s in segs]
    pickle.dump(res, open(f, "wb"))
    n = sum(len(d) for v in res.values() for d in v)
    print(f"{folder.name}: {len(res)} bags, {n} samples ({n / 600:.1f} min) -> {f}", flush=True)
