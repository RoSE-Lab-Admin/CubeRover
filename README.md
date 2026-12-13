# CubeRover
ROS Source Build files for the RoSE Lab CubeRover

## Running the rover

---

### Session startup — do this every session

**Step 0 — start the rover Pi and OptiTrack.**

Rover Pi (SSH in a separate terminal):
```bash
ssh rosey@192.168.2.50
source CubeRover_URDF/install/setup.bash
ros2 launch rosey_bringup hardware_startup.launch.py
```

Wait until you see `[roseybot_base_controller] Configured and activated`.

OptiTrack:
```bash
./optitrack.sh
```

**Clock sync and Zenoh restart (all devices).** Do this at the start of a session, after a
reboot, or when Zenoh fails mid-run ("Unable to connect to a Zenoh router", rover not moving,
`check_nav2_ready: planner_server not active yet`). Always the workstation (Slade,
192.168.2.10) first.

1. Clock sync. On Slade (the time server):
   ```bash
   sudo systemctl restart chrony
   ss -uln | grep ':123 '          # must show 0.0.0.0:123
   ```
   On the Pi and the NUC:
   ```bash
   sudo systemctl restart chrony
   sudo chronyc makestep           # step now instead of slewing for ~30 min
   chronyc sources -v              # 192.168.2.10 should be marked ^*
   chronyc tracking                # "System time" should be a few ms
   ```
   `^?` for 192.168.2.10 means the client can't reach Slade: restart chrony on Slade again,
   then repeat on the client.

2. Zenoh routers. On Slade first, then the Pi (and the NUC if
   `systemctl list-units --all | grep -i zenoh` lists a router there):
   ```bash
   sudo systemctl restart zenoh-router.service
   ```

3. Check on Slade:
   ```bash
   ros2 topic list | grep -E "dynamic_joint_states|cmd_vel_out"   # rover topics are back
   clockcheck                                                      # rover clock offset well under 0.1 s
   ```

---

### Autonomous trials (one command, N trials)

`autonomous_trials.launch.py` runs the whole exploration loop: it launches Nav2 itself, then for
each trial picks a goal -- `gp_explorer_gpu.py`'s information-based goal by default, or the next
leg of a spiral with `waypoint_mode:=spiral` -- records a bag while the rover drives there, and
(optionally) retrains the dynamics model. It is the only terminal needed besides step 0.

**Activate the CUDA env first** — `colcon build` needs it (the MPPI controller builds against its
PyTorch), and `autonomous_trials.py` calls `gp_explorer_gpu.py` (and the dynamics-model
training) under whatever Python environment it was itself launched with, so the env has to be
active *before* `colcon build` and the `ros2 launch` call, not inside it:

```bash
cd CubeRover_waypoints/
source /opt/ros/jazzy/setup.bash
source ~/cuda_end/bin/activate
colcon build          # only needed if source files changed
source install/setup.bash
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir
deactivate
```

**Flags:**

| Flag | Default | Meaning |
|---|---|---|
| `bag_dir` | *(required)* | Where the bags are recorded and read from (also `gp_explorer_gpu.py --bag-dir`). |
| `n_trajectories` | `25` | Number of trials to run. |
| `retrain_dynamics` | `false` | Retrain the currently-deployed dynamics model (whichever `dynamics_mode`/`nn_hidden_width` is set in `nav2_param2.yaml` — linear or one of the MLP widths) after every trial, on the bags collected so far in `bag_dir`, and redeploy it live for the next trial. No-op (logs a warning, stays disabled) if `dynamics_mode: "kinematics"` — nothing to retrain. |
| `warm_start` | `true` | Continue training from the currently-deployed weights instead of a fresh init. Only affects the MLP case — linear fitting is a single closed-form solve, so there's nothing to warm-start from there. |
| `retrain_subset` | `false` | Train on a random subset of the previously-collected bags + the trajectory just collected (always included), instead of every bag collected so far. |
| `retrain_subset_fraction` | `0.3` | Fraction of the *previously existing* bags to sample when `retrain_subset:=true`. Unused otherwise. |
| `train_from_scratch` | `false` | Runs the first `from_scratch_n_bootstrap` trials under pure kinematics (regardless of what's deployed in `nav2_param2.yaml`), then trains a fresh MLP from a blank init on just that data (including `initial_bag`) and keeps updating it every trial after. Weights are saved per-iteration under `bag_dir/from_scratch_weights/` and pushed to the live controller via `nn_model_path` — the shared deployed model under `nav2_mppi_controller`'s share dir is never read from or written to. Takes over from `retrain_dynamics` if both are set (logs a warning). |
| `from_scratch_n_bootstrap` | `5` | Number of initial kinematics-only trials (not counting `initial_bag`, which is included in the dataset regardless) before the first from-scratch fit. |
| `failure_weighting` | `true` | When retraining, weight samples from failed trials ×2 and no-progress stretches ×3 (capped at ×5) in the MLP loss. |
| `symmetry_augmentation` | `false` | When retraining, also train on mirrored copies of the data (left/right ×0.5, forward/backward ×0.25, both ×0.25; validation stays on real data only). |
| `async_training` | `false` | `train_from_scratch` only (ignored with a warning otherwise): train each iteration in a background process while the next trial is planned and driven, instead of between trials. Trial *i* then drives on the model trained through trial *i−2* (one trial older than serially); if that model isn't finished when the previous trial ends, the run waits for it. Each background training writes its output to `bag_dir/from_scratch_weights/train_trialNN.log`. |
| `async_serial_trials` | `15` | With `async_training:=true`: trials 1 to N still train serially (between trials), because early on training is quick and each new trial changes the model the most. The background training starts at trial N+1. `0` = background from the first trained model on. |
| `terrain_nn` | `false` | With `train_from_scratch` or `retrain_dynamics` (MLP only): train the terrain MLP instead. It also takes the rover's pitch and roll (base_link attitude from OptiTrack) and predicts sideways motion. In MPPI's rollouts, step 0 uses the measured pitch/roll; later steps place the four wheels at the predicted pose on a GP ground map of the arena (fit on the wheel contact points, refit at every retrain, same GP as `gp_explorer_gpu.py`) and fit a plane through them (since 11/22; before, the slope of the map at the rover centre), plus a small linear calibration to the measured attitude. Offline on the 10/28-11/21 bags the wheel plane is ~30 % closer to the measured pitch/roll in the lawnmower runs (0.8-1.0 vs 1.3-1.5 deg rms). Map and calibration are stored inside the model file; the controller recognises a terrain model by itself. Checkpoints are named `mlp<W>_terrain_*` (`from_scratch_weights/`, or `terrain_weights/` with `retrain_dynamics`, where the shared deployed model drives until the first retrain). |
| `terrain_gp` | `false` | With `train_from_scratch`: instead of an MLP, fit kinematics with slip learned from the slope. The GP ground map (as for `terrain_nn`) gives the wheel-plane slope under the rover; a second GP maps it (climb along the direction of travel, side slope) to linear and angular slip ratios: v = v_cmd·(1 − s_x), ω = ω_cmd·(1 − s_ω). Refit every trial (~10 s on the CPU), checkpoints `from_scratch_weights/slip_gp_trialNN.pt`. Takes over from `terrain_nn` if both are set. |
| `waypoint_mode` | `gp` | How each trial's goal is chosen. `gp`: `gp_explorer_gpu.py`'s information-based goal. `spiral`: the next leg of a spiral (`nav2_stack/spiral.py`) instead -- it starts on a circle of `spiral_radius` around the spiral centre, grows by 0.5 m per loop until it would come within 0.75 m of a wall, then shrinks back, always counter-clockwise. One bag per leg: inner circle -> outside, or outside -> inner circle (or as far as the rover gets). `lawnmower`: lanes along x, `lawnmower_spacing` apart, each the longest stretch at its height that keeps 0.75 m from walls and craters (>= 3 m); lane changes are S-curves of two 1.5 m arcs, so the rover never turns around and the lanes alternate forward / reverse. One bag per lane (S-curve onto the lane + the lane). Passes alternate up and down, and each pass shifts its lanes by a third of `lawnmower_spacing` (cycling through 3 positions), so the next pass drives the strips between the previous lanes; the number of lanes per pass is whatever fits (6/5/5 with 0.8 m, 10-11 with 0.4 m on the current map). Between passes the rover takes a shorter S-curve onto the nearest lane of the next pass. Leg i is deterministic for a given map and spacing, so resumed runs continue the same pattern. Always path mode (`nav2_stack/lawnmower.py`). The initial bag drives to the first leg's start instead of (0, 0) (see below). Each trial's points are kept as `bag_dir/traj_NN_spiral.csv` / `traj_NN_lawnmower.csv`. In path mode (spiral with `spiral_drive:=path`, lawnmower) `PathAlignCritic` is switched on automatically at startup (and off for the other modes). |
| `waypoint_mode` `gp_dyn` / `dyn` | | Dynamics exploration (12/04, `nav2_stack/dynamics_explorer.py`): besides exploring the map, drive commands the dynamics model has not seen. A dynamics trajectory holds one `[vx, wz]` (grid vx −0.2…0.2 step 0.05 × wz −0.63…0.63 step 0.09, without |vx| below MPPI's deadband 0.08 m/s (`VelocityDeadbandCritic`; so no turns on the spot) and without turns tighter than `dyn_min_radius`: 66 commands with 0.3 m) for `dyn_hold_s`, open loop on `/cmd_vel`, from rest. Only commands for which kinematics, kinematics with 0.25× the yaw rate (the real rover turns much less than commanded), straight (no turning: slow commands turned at only 0.02-0.17× on 12/06) **and** the current from-scratch model (plain MLP, or a terrain model -- `terrain_nn` MLP, `terrain_gp` slip GP, or `retrain_dynamics` with `terrain_nn` -- rolled out like the controller does: measured pitch/roll at the start, its own height map's attitude along the path, its lateral output; 12/06 offline on 52 recorded segments: 0.04 m off after 5 s, kinematics 0.30 m) all predict the footprint stays ≥ 0.5 m from every lethal cell (start included) are allowed; the trajectory is cancelled (zero sent) when the measured clearance drops below 0.4 m, the pose goes stale or `safety_stop` fires. The safety watchdog itself is not running during these (it lives in `waypoint.launch.py`). `gp_dyn`: every gp trial is followed by `dyn_ratio` dynamics trajectories in their own bag `dyn_NN` (skipped if the gp trial left the rover trapped); retraining runs after both. `dyn`: no gp trials -- a trial is `dyn_block_size` dynamics trajectories in bag `dyn_NN`; if nothing is feasible where the rover is, Nav2 first drives it to a random open spot (bags in `<bag_dir>_reposition/`, never trained on). Every trajectory: `bag_dir/dynamics_exploration.csv` (command, score, feasible count, predicted / measured clearance, outcome). 12/04 offline replay (plain MLP, pool of recorded data): 2 dynamics trajectories per gp trial lowered the held-out yaw-rate error ~25-35 % at 8 min of data and ~17 % at 20 min vs gp only. |
| `gp_max_path_length` | `3.0` | `waypoint_mode:=gp` / `gp_dyn` only: the GP explorer only picks goals whose planned path is at most this long (m; `gp_explorer_gpu.py --max-path-length`). Goals are also only sampled within this straight-line distance; if no planned path qualifies, all candidates are scored (logged). Default 3 m since 12/12 (same final coverage, ~4-5x better at 30-45 m, twice the turning data); `0` = off. |
| `gp_novelty_weight` | `0.5` | `waypoint_mode:=gp_novel` only: GP goals scored by `(1 - w) x coverage + w x novelty`, both rescaled 0..1 over the candidates of each decision. Novelty = how far the dynamics-NN inputs along the planned path are from everything recorded in `bag_dir` (mean distance to the 5 nearest input windows). The commands along each path are predicted by inverting the dynamics model the controller runs at that moment (kinematics, the from-scratch checkpoint, or the fixed terrain model); see `nav2_stack/command_novelty.py`. Every candidate's terms go to `bag_dir/novelty_scores.csv`. |
| `nn_history_steps` | `-1` | Past commands in the dynamics NN's input for this run (`0` = current command only): models are trained with it and the controller is switched to it at startup. `-1` = `nav2_param2.yaml`'s `nn_history_steps`, which is `0` since 12/12 (was 4; no measurable difference after ~40 m of data). With `terrain_model`, the controller is switched to the fixed model's own history (4 for `terrain_1209`). Note: `nav2_param2.yaml` now starts the controller in `dynamics_mode: kinematics`; trials switch to `neural_network` when they deploy a model. |
| `dyn_select` | `cosine` | `gp_dyn` / `dyn`: how the command is chosen among the feasible ones. `cosine`: lowest mean (over its 5-step NN input windows, normalized as the NN sees them) of the highest cosine similarity to any window recorded in `bag_dir` so far -- ranks by *direction* in input space, not magnitude. In runs that train a terrain model every window also carries pitch and roll (/ 0.1 rad, as the terrain model scales them): measured in the bags, along the terrain model's predicted path for a candidate (the measured attitude at the start before there is a terrain model), so a command counts as new if it has not been driven on such a slope yet. `distance`: largest mean Euclidean distance to the nearest recorded window. `random`: uniform (the control). |
| `dyn_ratio` | `2` | `gp_dyn`: dynamics trajectories after every gp trial. |
| `dyn_block_size` | `6` | `dyn`: dynamics trajectories per trial / bag (~ one gp trial's driving). |
| `bag_check` | `true` | OptiTrack sanity check of the live pose before each trial and of every finished bag; pauses for `ros2 run nav2_stack bag_check_prompt <bag_dir>` when something looks faulty (see below). |
| `dyn_min_radius` | `0.3` | `gp_dyn` / `dyn`: tightest commanded turn \|vx\|/\|wz\| (m) -- the kinematics radius; the real rover turns ~4x wider (yaw rate ~0.25x the command at 0.2 m/s, less when slower), so 0.3 m ≈ 1.2 m driven at 0.2 m/s. 0.32 m = MPPI's full lock at full speed. |
| `dyn_hold_s` | `5.0` | `gp_dyn` / `dyn`: seconds each command is held (full lock needs ~1.6 s through the rate limiter since 12/09, angular.z.max_acceleration 0.4; ~3 s before). |
| `spiral_drive` | `path` | `waypoint_mode:=spiral` only. `path`: drive to the leg's start, then the leg itself goes straight to the controller (`FollowPath`, no global planner, no replanning), in whichever gear the rover faces: if it faces more than 90° away from the spiral's direction there, the whole leg is driven in reverse (one gear per leg, no turning around). Needs `PathAlignCritic` on, see below. `waypoints`: waypoints every 1 m along the leg, and the goal is kept ~1.5 m ahead of the rover's progress along it, so it is planned by the global planner but the rover never stops in between. |
| `spiral_radius` | `1.8` | `waypoint_mode:=spiral` only: radius of the inner circle = the tightest turn (m). Larger than ~2.3 m does not fit the current arena with 0.75 m wall clearance. |
| `lawnmower_spacing` | `0.4` | `waypoint_mode:=lawnmower` only: distance between lanes (m). 0.4 since 12/11 (was 0.8). |
| `lawnmower_clearance` | `0.75` | `waypoint_mode:=lawnmower` only: lanes keep at least this far (m) from walls and craters in the map. 0.75 since 12/02 (was 0.6): on the 11/24 map 6/5/5 lanes per pass and the closest lane end 0.80 m from an obstacle (0.6: 6/6/6, 0.60 m), because the early NN models got trapped at the walls. Changes the whole lane pattern, so resume a run with the value it started with. |
| `early_goal_clearance` | `1.25` | `train_from_scratch` with `waypoint_mode:=gp`: the last bootstrap trial and the next 3 (trials 5-8 with the defaults) only take GP goals at least this far (m) from walls and craters (normally 1.0, `gp_explorer_gpu.py --min-clearance`): the first NN trial starts where the last bootstrap trial ended, and the first models drove into the walls (11/30, 12/02). `<= 0` = off. |
| `lawnmower_drive` | `zigzag_heading` | `waypoint_mode:=lawnmower` only. Default `zigzag_heading` since 11/21 (with the defaults below = the V6 setup, the best of the 11/21 live runs V2-V8). `path`: the S-curve lanes above, straight to the controller (path mode). `zigzag`: one goal per trial, planned and driven like a GP goal -- the next lane's end on the other side (east, west, east, ... one lane further north each time, back south on the shifted lanes), any arrival heading. Since 12/11 the bottom lane (the first trial) and the top lane (end of the first pass up) are each also driven along their whole length once per run, one extra trial each (`lawnmower.EDGE_LANES`), as an explicit path from where the rover is onto the lane and along it (`lawnmower.edge_path`, `follow_mode:=path`, no planner): the diagonals alone left the north edge uncovered in the 12/11 0.4 m run, and planned edge legs curved through the middle (arc mode). An edge lane driven badly (less than 80 % of it within 0.12 m of the lane height, `lawnmower.EDGE_MIN_COVER` / `EDGE_TOL`) is driven straight back once as the next trial (again an explicit path); the zigzag then continues mirrored. Return trips are recorded in `bag_dir/edge_returns.csv`, so resumed runs keep the pattern. `zigzag_heading`: the same, but `GridBasedCustom` only accepts plans that arrive heading E-W (either way) within `lawnmower_heading_tolerance` (fork param `goal_heading_tolerance_deg`, set at startup and reset to -1 = off when the run ends). In both zigzag modes `PathAlignCritic` stays off unless `lawnmower_path_align:=true`. |
| `lawnmower_heading_tolerance` | `20.0` | `lawnmower_drive:=zigzag_heading` only: allowed arrival heading off E-W (deg). The planner's "close enough" shortcut (a plan ending within its 0.25 m `tolerance` of the goal) has to meet it too. |
| `lawnmower_cusp_tolerance` | `30.0` | `lawnmower_drive:=zigzag` / `zigzag_heading`: `GridBasedCustom` only plans a gear change (three-point turn) while the rover points within this many deg of E-W, so turns shuffle along the lanes instead of N-S across them (fork param `cusp_heading_tolerance_deg`, set at startup, reset to -1 when the run ends). If no path exists under the rule, that one plan is made without it (logged as `cusp fallback`); the next 1 Hz replan tries the rule again. Default 30 (V6; 50 in V8 brought N-S 3-point turns back); `< 0` = off. |
| `path_align` | `auto` | `PathAlignCritic` for every waypoint mode. `auto`: as before (on for the spiral / lawnmower path drives, `lawnmower_path_align` for the zigzag drives, off for `gp`). `on` / `off`: every trial. `alternate`: odd trials on, even trials (and the initial bag) off -- an A/B comparison within one run (same network, terrain and goal mix). With on/off/alternate the weight is `path_align_weight` (default `14.0`) and each trial's setting goes to `bag_dir/path_align.csv`. |
| `lawnmower_path_align` | `true` | `lawnmower_drive:=zigzag` / `zigzag_heading`: switch `PathAlignCritic` on for the run (pulls MPPI back onto the plan's line instead of only heading along it), with `cost_weight` `lawnmower_path_align_weight` (default `14.0`, the stock value; the yaml's 30 is tuned for path mode). Set at startup; the controller starts fresh from the yaml every launch. Added 11/21 for the V5 live test: in V2-V4 the rover drifted 12-31 cm off its plan before most bad lanes. |
| `lawnmower_cusp_start_tolerance` | `60.0` | With `lawnmower_cusp_tolerance`: reversing the rover right where it is (while it moves) may be up to this many deg off E-W -- the rover reaches planned gear changes a bit further turned than planned (fork param `cusp_start_heading_tolerance_deg`). |
| `lawnmower_approach_length` | `0.5` | `lawnmower_drive:=zigzag_heading`: the last this many m of every plan stay within `lawnmower_heading_tolerance` of E-W, not just the last pose (fork param `goal_approach_length`); `<= 0` = off. |
| `lawnmower_cusp_tail` | `-1.0` | Zigzag drives: override `GridBasedCustom` `cusp_tail_length` (m) for the run; `< 0` (default) = keep the yaml value -- since 11/22 0.25 m, after gear changes only (`cusp_tail_before: false`), for all runs (the V6 lawnmower setting; was 0.6 m before and after). |
| `lawnmower_cusp_tail_before` | `false` | With `lawnmower_cusp_tail >= 0`: the tail also BEFORE a gear change (fork param `cusp_tail_before`; yaml since 11/22: false). Before a gear change the rover still has momentum, so turning into it is fine. |
| `lawnmower_momentum_zone` | `-1.0` | Zigzag drives: override `GridBasedCustom` `momentum_zone_length` (m) for the run; `< 0` (default) = keep the yaml value (0.4 m since 11/22, for all runs; was 0.5). |
| `lawnmower_free_start_reversal` | `false` | Zigzag drives: stopping and reversing the MOVING rover at a replan's start does not count toward the 2-gear-change ban (fork param `free_start_reversal`; still pays `motion_reversal_penalty`). Experimental, off: offline it changed almost nothing on its own. |
| `record_markers` | `false` | Also record every OptiTrack marker of the rigid body (`/FitRosey_passive/marker<N>/pose`, ~1000 msg/s) in the trial bags, to check or redo the rigid body -> `base_link` calibration (`scripts/rover_calibration/marker_calibration.py`, `config/rover_geometry.yaml`). |
| `record_camera` | `false` | Also record the front mast camera in the trial bags: `/mastcam/front/color/image_raw/compressed`, `/mastcam/front/depth/image_rect_raw/compressedDepth`, both `camera_info` topics and `/mastcam/front/extrinsics/depth_to_color`. |
| `spiral_centre_x`, `spiral_centre_y` | `0.0` | `waypoint_mode:=spiral` only: the spiral's centre. (-1.0, 0.2) leaves the most room in the current arena. |
| `start_rviz` | `true` | Launches `rviz2` alongside everything else. Set to `false` to skip it. |

Example with retraining on:
```bash
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir \
    retrain_dynamics:=true warm_start:=true retrain_subset:=false
```

Example with train-from-scratch on:
```bash
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir \
    train_from_scratch:=true from_scratch_n_bootstrap:=5
```

Example with train-from-scratch and asynchronous training (serial for the first 15 trials):
```bash
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir \
    train_from_scratch:=true async_training:=true
```

Example with train-from-scratch and the terrain model (also works with `async_training:=true`):
```bash
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/new_bag_dir \
    train_from_scratch:=true terrain_nn:=true
```
- Use a new `bag_dir`: terrain checkpoints (`from_scratch_weights/mlp<W>_terrain_trialNN.pt`) are
  never resumed from plain ones, so a directory with a plain from-scratch run would start over
  from kinematics. To train on bags from earlier sessions too (e.g. the hills bags), copy them
  into `bag_dir` before launching; they then also go into the GP height map, so only copy bags
  recorded on the same terrain.
- Every training prints `terrain: + pitch, roll inputs ...` and the GP -> OptiTrack calibration,
  e.g. `pitch = 1.06 * pitch_gp + 0.03 * roll_gp -4.55 deg (residual rms 2.0 deg)`. A residual
  well above ~3 deg means the GP map fits the terrain poorly.
- After each new model, `controller_server` logs `NNDynamics: ... terrain=yes`.

Example with spiral waypoints instead of the GP explorer (any training flags can be added, e.g.
`train_from_scratch:=true terrain_gp:=true`):
```bash
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/new_bag_dir \
    waypoint_mode:=spiral spiral_radius:=1.8
```
- Radii worth trying: 1.5, 1.8, 2.0 m. Legs are ~4-9 m around (0, 0) and up to ~19 m around
  `spiral_centre_x:=-1.0 spiral_centre_y:=0.2`.
- `PathAlignCritic` is switched on automatically for `spiral_drive:=path` (and the lawnmower).
  It keeps the controller on the leg instead of cutting inside the spiral (offline, leg of r 1.8 m
  driven forward: 35-44 cm inside without enough weight, 12 cm at the configured weight 30;
  reverse: 6 cm). In `nav2_param2.yaml` it stays `enabled: false` -- with GP goals (replanned every
  second) it did worse on 11/06 -- and `autonomous_trials` sets it per waypoint mode at startup.
- In path mode the leg being driven is not planned, so `path_follower` publishes it on `/plan` itself (every second while it is driven) -- an rviz Path display on `/plan` (fixed frame `world`) shows it, and the bags record it.
- Offline (kinematic simulator) so far only. `spiral_drive:=waypoints` often ends up driving the
  spiral in reverse while turning (the start heading is arbitrary and the planner keeps the gear
  it is moving in).

Example with the lawnmower path mode (lanes 0.8 m apart, S-curves, `PathAlignCritic` on automatically):
```bash
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/new_bag_dir \
    waypoint_mode:=lawnmower lawnmower_drive:=path lawnmower_spacing:=0.8
```

Zigzag (one planned goal per lane end, like GP goals). The default lawnmower setup since 11/21
(V6: `zigzag_heading`, arrival within 20 deg of E-W, gear changes within 30 deg of E-W, cusp tail
0.25 m after gear changes only, momentum zone 0.4 m, `PathAlignCritic` weight 14) is just:
```bash
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir waypoint_mode:=lawnmower
```
Variants:
```bash
# any arrival heading, no gear-change rule
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir \
    waypoint_mode:=lawnmower lawnmower_drive:=zigzag lawnmower_cusp_tolerance:=-1
# the old S-curve path mode
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir \
    waypoint_mode:=lawnmower lawnmower_drive:=path
```

Example with train-from-scratch and the slope-slip GP model (same notes as above; each fit prints
the slip it learned, e.g. `slip GP linear: ... GP at level +0.21 / climb +10 deg +0.36 / ...`):
```bash
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/new_bag_dir \
    train_from_scratch:=true terrain_gp:=true
```

The four 50-trajectory comparison runs (GP vs lawnmower waypoints, terrain NN vs kinematics).
Use a new, empty `bag_dir` for each:
```bash
# GP waypoints, terrain NN trained from scratch, asynchronous training
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir train_from_scratch:=true terrain_nn:=true async_training:=true n_trajectories:=50 waypoint_mode:=gp

# GP waypoints, kinematics only (from_scratch_n_bootstrap:=1000 = never trains)
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir train_from_scratch:=true from_scratch_n_bootstrap:=1000 n_trajectories:=50 waypoint_mode:=gp

# Lawnmower waypoints, terrain NN trained from scratch, asynchronous training
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir train_from_scratch:=true terrain_nn:=true async_training:=true n_trajectories:=50 waypoint_mode:=lawnmower

# Lawnmower waypoints, kinematics only
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir train_from_scratch:=true from_scratch_n_bootstrap:=1000 n_trajectories:=50 waypoint_mode:=lawnmower
```
The dynamics-exploration comparison runs (12/04, plain NN; compare with the plain-NN GP runs
`rosbags_12_03_26_unaware_of_terrain_nn_gp*` by minutes of driving data, not trial count).
Use a new, empty `bag_dir` for each:
```bash
# GP + 2 cosine-chosen dynamics trajectories per trial, plain NN from scratch, asynchronous training
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir train_from_scratch:=true terrain_nn:=false async_training:=true n_trajectories:=50 waypoint_mode:=gp_dyn dyn_select:=cosine dyn_ratio:=2

# the same with random commands (control)
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir train_from_scratch:=true terrain_nn:=false async_training:=true n_trajectories:=50 waypoint_mode:=gp_dyn dyn_select:=random dyn_ratio:=2

# dynamics trajectories only (6 per trial), cosine
ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir train_from_scratch:=true terrain_nn:=false async_training:=true n_trajectories:=50 waypoint_mode:=dyn dyn_select:=cosine
```
- A run can be resumed with the same command after a crash (e.g. a Zenoh router failure): first
  delete the empty or partial last `bag_NN/` and its `traj_NN_*.csv`, then relaunch.
  In `gp_dyn` / `dyn` also delete a partial last `dyn_NN/`.

Other behavior:
- If `bag_dir` has no `initial_bag` yet, one is collected automatically by driving to the
  origin `(0,0)` first — no need to separately do the "Before the first run" step below.
  With `waypoint_mode:=spiral` / `lawnmower` it instead drives to the first leg's start and
  arrives lined up with the leg (facing either way along it; both are planned, the shorter
  path is driven), always under kinematics: for that drive `GridBasedCustom`'s
  `ignore_goal_heading` and `arc_mode_enabled` are switched off and the controller is
  reloaded with `dynamics_mode` kinematics if something else is deployed; all of it is put
  back afterwards. Trial 1 then starts right on the leg. If the drive fails, trial 1 drives
  to the leg's start the usual way (any heading).
- Re-running with an existing `bag_dir` resumes: numbering continues after the last `bag_NN`,
  and `train_from_scratch` continues from the newest checkpoint in `from_scratch_weights/`.
- If `gp_explorer_gpu.py` fails (e.g. a Nav2 action server isn't up yet), it's retried up to
  3 times before the whole run aborts with a clear error (`waypoint_mode:=gp`).
- No path out (12/02): if a goal fails, the escape does not apply, and `GridBasedCustom` confirms twice that it cannot plan from the
  rover's pose, `path_follower` drives out open loop, like with the joystick: straight or a full-lock arc (0.2 m/s, 0.63 rad/s --
  the rover really turns on ~1.2 m, 0.22x the commanded yaw rate, 11/30 kinematics bags), whichever gets clear of the wall soonest
  (simulated from rest through the Pi's rate limiter, valid for real turn rates 0.17-0.29x the command, on a 0.05 m copy of the costmap;
  a second attempt from wherever the first one ended), until the footprint is 0.5 m clear and `GridBasedCustom` can plan
  to the goal; only motions that end >= 0.2 m clear count; at most 2.0 m / 90 deg, at most 2 per goal (`nav2_stack/recovery.py`,
  `escape.py`; the stuck escape uses the same motions now, without the 0.2 m rule). Both first send zero until the applied command
  (`cmd_vel_out`) has settled (the arcs are simulated from rest), and judge "driving further in" by how deep the footprint gets into
  an obstacle (+4 cm allowed when choosing, stop at +6 cm), not by how many footprint points touch it (12/02 bag 35: along a
  straight wall every motion stopped within 1-12 cm). Each one is a row in `bag_dir/recovery.csv`. If it fails the run PAUSES (the next trial would start in the same
  trap): drive the rover into the open, then `touch bag_dir/RESUME`.
- **OptiTrack check** (`bag_check:=true`, default; `nav2_stack/bag_check.py`): before each trial the live pose
  must be recent (< 2 s) and roughly level (|pitch|, |roll| <= 25 deg), and every finished bag (`initial_bag`,
  `bag_NN`, `dyn_NN`; not the `_reposition` ones) is checked before anything uses it: more than 1 % of the poses
  beyond 25 deg (12/06: the rigid body was picked up flipped, pitch ~-55 / roll ~180 deg, and spoiled every
  model of the run), no `/FitRosey_passive/pose` / fewer than 30 poses / < 60 Hz, more than 3 jumps > 5 cm
  between consecutive poses, or no OptiTrack (gaps > 0.25 s, frozen pose) for more than 10 % of the driving
  time. If anything looks faulty the run PAUSES (rover idle) until you answer in a second terminal (ROS
  sourced): `ros2 run nav2_stack bag_check_prompt <bag_dir>` (shows why; ENTER = continue, q = stop the
  run) -- keep it open the whole run, it waits for the next pause. Continue accepts only that bag / pose; the
  next faulty one pauses again. Stop ends the run and leaves the bag where it is: remove it before resuming
  in that folder. Every check is a row in `bag_dir/bag_checks.csv` (ok / approved / rejected). Without the
  helper: `echo continue > <bag_dir>/BAG_CHECK_DECISION` (or `echo stop > ...`). Offline:
  `python3 -m nav2_stack.bag_check FOLDER ...` (12/06: 1 of 1851 bags since 11/18 flagged, the aborted
  11/23 lawnmower_nn bag_19 with 9 poses).
- If a trial's rover makes no progress toward its goal for 60 s, that trial is stopped and
  recorded as stalled (bag kept, possibly short) rather than hanging the whole run. With
  `waypoint_mode:=spiral`, progress is the distance still to go *along the leg*, not the
  straight-line distance to its end (which does not shrink steadily on a spiral).
- A trial that recorded no movement at all is discarded and retried (up to 3 times).
- Each trial bag records `/FitRosey_passive/pose`, `/dynamic_joint_states`, `/cmd_vel`,
  `/roseybot_base_controller/cmd_vel_out`, `/plan`, `/optimal_trajectory`,
  `/optimal_trajectory_model`, `/imu/data` and `/imu/rpy`. Outcomes go to
  `bag_dir/trial_outcomes.csv`; with `train_from_scratch`, `bag_dir/deployed_models.csv`
  records which model drove each bag.
- The terrain GP (x, y -> z) of `gp_explorer_gpu.py`, `gp_uncertainty.py` and the terrain models is a
  map of the ground itself since 11/22: it is fit on the four wheel contact points of every pose
  (OptiTrack -> base_link -> wheel contacts, `config/rover_geometry.yaml`; `MAP_POINTS` in
  `gp_explorer_gpu.py`, `"centre"` = the rover-centre track as before), and the GP explorer scores
  candidate paths along their left and right wheel tracks.
- After the initial bag and every trial (all waypoint modes), `gp_uncertainty.py` trains the terrain
  GP (x, y -> z, the same GP as `gp_explorer_gpu.py`) on every bag so far and appends one row to
  `bag_dir/gp_uncertainty.csv` (only ever appended, also on resume; ~5-7 s on the GPU, a
  subprocess, never fatal). `integrated_var` is the GP's latent variance var[f] (height
  uncertainty without the measurement noise) summed over a fixed 0.1 m grid of the reachable
  arena (>= 0.75 m from walls and craters, `n_grid` points), with the hyperparameters re-fitted on
  the run's data (`lengthscale`, `outputscale`, `noise` in the row) -- it also moves when they move.
  `integrated_var_fixed` uses one fixed set of hyperparameters (fit on the pooled 11/21 lawnmower
  runs), so it depends only on where the rover has driven, falls monotonically, and is the column
  to compare runs and waypoint modes with.
- With retraining on (and `async_training` off), each trial takes noticeably longer (training
  time is added on top of gp_explorer + drive time), and redeploying briefly cycles
  `controller_server`'s lifecycle between trials — verify this doesn't upset anything on your
  setup with a short 1-2 trial run before trusting it for a full unattended batch.
- See `src/nav2_stack/nav2_stack/autonomous_trials.py`, `dynamics_retrain.py` and `spiral.py` for
  exact behavior. Goals are driven by the same `waypoint.launch.py` / `path_follower.py` as the
  manual steps below; only `spiral_drive:=path` bypasses the global planner (the leg goes straight
  to the controller via `FollowPath`).

---

### Manual runs (separate terminals)

The same loop as above, one step at a time. Do step 0 first.

#### Before the first run — record an initial bag

Do a short manual drive while recording a bag so the GP has some training data:

**Terminal 1** — record a bag:
```bash
ros2 bag record /FitRosey_passive/pose /dynamic_joint_states /cmd_vel /roseybot_base_controller/cmd_vel_out /plan /optimal_trajectory /optimal_trajectory_model /imu/data /imu/rpy -o initial_bag
```

Stop recording (`Ctrl+C`) after the drive.

`/optimal_trajectory` is MPPI's chosen command sequence drawn as if the rover
followed the commands exactly; `/optimal_trajectory_model` is the same sequence
as predicted by the dynamics model selected by `dynamics_mode` (kinematics,
linear or neural network) -- i.e. what the controller believes will happen.
They are identical in kinematics mode.

#### Each exploration run

**Terminal 1** — build and launch Nav2 (the CUDA env has to be active for `colcon build`):
```bash
cd CubeRover_waypoints/
source /opt/ros/jazzy/setup.bash
source ~/cuda_end/bin/activate
colcon build          # only needed if source files changed
source install/setup.bash
ros2 launch nav2_stack nav2.launch.py
```

Wait for: `[lifecycle_manager] All lifecycle nodes are active`

**Terminal 2** — run the GP explorer to pick the best goal (requires current rover position):
```bash
cd CubeRover_waypoints/
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source ~/gp_env/bin/activate
python3 src/nav2_stack/nav2_stack/gp_explorer.py \
    --bag-dir ~/bag_dir --name traj_01
```
**or**
```bash
cd CubeRover_waypoints/
source /opt/ros/jazzy/setup.bash
source install/setup.bash
source ~/cuda_end/bin/activate
python3 src/nav2_stack/nav2_stack/gp_explorer_gpu.py \
    --bag-dir ~/bag_dir --name traj_01
deactivate
```

The script saves the best `(x, y)` into `src/nav2_stack/pose.csv`.

**Terminal 2** (same terminal, after updating pose.csv) — record a new bag and drive:
```bash
ros2 bag record /FitRosey_passive/pose /dynamic_joint_states /cmd_vel /roseybot_base_controller/cmd_vel_out /plan /optimal_trajectory /optimal_trajectory_model /imu/data /imu/rpy -o bag_01 &
ros2 launch nav2_stack waypoint.launch.py
```

The bag records in the background while the rover drives. Stop the bag after the run (`kill %1` or `fg` then `Ctrl+C`).

Repeat from **Terminal 2** for the next iteration.
