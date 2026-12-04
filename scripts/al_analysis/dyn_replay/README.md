# Dynamics-exploration replay (12/04)

Offline test of whether driving commands chosen to explore the dynamics model's input space,
in addition to GP exploration, makes the plain dynamics MLP learn faster. It led to
`waypoint_mode:=gp_dyn` / `dyn` (`nav2_stack/dynamics_explorer.py`).

Pool-based: every strategy only chooses **which recorded data** is added and in which order; the
ground truth is always the recorded OptiTrack motion. So it can only pick commands that were
actually driven at some point (the pool's dynamics chunks are the October arc tests and flat MPPI
runs).

| Script | What it does |
|---|---|
| `extract.py [--raw] FOLDER ...` | Caches `dynamics_retrain`'s 10 Hz segments per bag folder in `~/AL_scripts/dyn_replay_cache/{bl,raw}/` (`--raw`: rigid-body pose uncorrected, for the old `/FitRosey_V1` bags). |
| `calib_v1.py [--write] FOLDER ...` | Estimates the old V1 asset's offset to the rover centre from the motion (the centre has no sideways motion; left/right turns give the same forward speed). Checked on passive data with a known calibration (within 0.3 deg / 1-2 cm). Result: `v1_calib.json` (+1.10 deg, (0.095, 0.021) m). |
| `replay.py OUT.json [--quick]` | The benchmark: strategies x budgets (2-20 min of driving) x 5 seeds; trains a fresh 2x128 MLP like `dynamics_retrain` at every budget and scores it on held-out sloped MPPI driving and flat diverse commands. GPU, ~1-1.5 h. |
| `summarize.py RESULTS.json PLOT.png` | Tables (mean +- s.e.) and the convergence plot. |
| `check_explorer.py` | Offline check of `dynamics_explorer.py` on real data: feasible commands at real GP end poses, the NN check with a real checkpoint, what each selection rule picks. |

Paths: bag folders under `~/AL_scripts` (env `AL_SCRIPTS`), caches in
`~/AL_scripts/dyn_replay_cache` (env `DYN_REPLAY_CACHE`). The 12/04 caches and results
(`results_1204.json/.log/.png`) are there.

To rerun from scratch (cuda_end python, ROS sourced; extract.py and check_explorer.py also need
`PYTHONPATH=~/CubeRover_waypoint/src/nav2_stack:$PYTHONPATH`):
```bash
cd scripts/al_analysis/dyn_replay
~/cuda_end/bin/python extract.py rosbags_12_02_26_kinematics_gp rosbags_12_02_26_kinematics_lm \
    rosbags_12_03_26_unaware_of_terrain_nn_gp rosbags_12_03_26_unaware_of_terrain_nn_gp_v2 rosbags_11_30_26_kinematics_gp
~/cuda_end/bin/python extract.py --raw arc_tests_1009 arc_tests_1009b arc_tests_1009c model_eval_1013 \
    model_eval_1016 rosbags_10_14_26_kinematics_baseline rosbags_10_16_26_nn_hist4_symmetry
~/cuda_end/bin/python replay.py results.json
python3 summarize.py results.json results.png
```

12/04 result (sloped held-out test, 5 seeds): GP + 2 dynamics chunks per GP trial lowered the
yaw-rate error ~25-35 % at 8 min of data and ~17 % at 20 min vs GP only (0.063 -> 0.042-0.046,
0.040 -> 0.033-0.034 rad/s); random selection was as good as cosine / distance / ensemble (best
early on); 2:1 and 3:1 equal, 1:1 weaker early. Caveats: the pool's chunks are flat-floor
October data, and this is open-loop prediction error, not closed-loop tracking.
