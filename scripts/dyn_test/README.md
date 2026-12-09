# Dynamics-exploration command test (manual, real rover)

Drive single dynamics-exploration commands (held `[vx, wz]`, especially the tight turns) on the
real rover with exactly the safety rules of `waypoint_mode:=gp_dyn` / `dyn`
(`nav2_stack/dynamics_explorer.py`), record them, and check how the rover really drove compared
with the predicted paths the safety check uses.

Safety rules (same as the trial modes):
- Never slower than 0.08 m/s (`--min-vx`, MPPI's `VelocityDeadbandCritic`; so no turns on the spot),
  never tighter than 0.3 m commanded radius `|vx|/|wz|` (`--min-radius`).
- A command is only driven if kinematics, kinematics at 0.25x the yaw rate (the real rover turns
  much less than commanded), straight (no turning) and, with `--model`, a from-scratch model
  (plain MLP, terrain MLP or slip GP) all predict the footprint
  stays >= 0.5 m from every lethal cell of the global costmap for the whole hold and the stop.
- While driving it is cancelled (zero sent) as soon as the measured clearance drops below 0.4 m or
  the pose goes stale. Ctrl-C sends zero too.
- **The safety watchdog is not running** (it only runs inside the trials' `waypoint.launch.py`),
  and nothing else is checked: keep a hand on the e-stop / joystick. Don't hold the joystick's
  deadman while a command runs (both would publish `/cmd_vel`).

## What to run

1. Session startup as for trials (README "Session startup"): rover Pi
   `ros2 launch rosey_bringup hardware_startup.launch.py`, OptiTrack `./optitrack.sh`, clock sync /
   Zenoh if needed.
2. In the background, on Slade (gives `/rover/pose` via `rover_pose` and the global costmap; nothing
   drives the rover while no goal is sent):
   ```bash
   source ~/cuda_end/bin/activate && source /opt/ros/jazzy/setup.bash && source install/setup.bash
   ros2 launch nav2_stack nav2.launch.py
   ```
   (Not `autonomous_trials` / `waypoint.launch.py` at the same time.)
3. Put the rover in open space (it needs >= 0.5 m from walls and craters along the whole command),
   then in a second terminal, same sourcing:
   ```bash
   python3 scripts/dyn_test/dyn_command_test.py --out ~/AL_scripts/dyn_test_$(date +%m_%d_%H%M)
   ```
   It waits for Nav2's costmap (falls back to the installed `map.pgm` after 60 s), starts a bag, then
   for every command shows the predicted clearance and asks: Enter = drive, s = skip, q = quit. A
   command that is not allowed where the rover is gets postponed (the first allowed one later in the
   list goes first); if none is allowed it asks you to move the rover (joystick) and press Enter.

   Options: `--commands tight` (default, 16: 0.2 m/s at wz 0.36 / 0.54 / 0.63, 0.15 at 0.45,
   0.1 at 0.27, both directions, forward then the tight ones in reverse),
   `--commands short` (6), or your own `--commands "0.2,0.63;0.1,-0.27"`; `--model
   .../from_scratch_weights/mlp128_trialNN.pt` (or `mlp128_terrain_trialNN.pt`, `slip_gp_trialNN.pt`)
   to also require a trained model to agree;
   `--hold 5`; `--auto` (no questions). Re-running with the same `--out` appends.

   **Faster / tighter turns (12/09, `--commands boost --hold auto`)**: 0.2 / 0.25 / 0.3 m/s at
   0.63 / 0.8 / 1.0 rad/s, both directions, then reverse at 0.3 m/s (22 commands; beyond MPPI's
   0.2 m/s / 0.63 rad/s, up to the base controller's 0.3 m/s / 1.0 rad/s -- faster is refused).
   Its tightest command is 0.2 m commanded radius (`--min-radius` defaults to 0.2 for this preset):
   the inner wheels still roll forward. `--hold auto` holds each command for the rate limiter's ramp
   (angular 0.4 rad/s^2 since 12/09: 1.6 s to 0.63, 2.5 s to 1.0 rad/s; 0.21 before) + `--steady` 3 s, i.e. ~4.6-5.5 s and up
   to ~2.2 m of driving: expect to reposition the rover often. Don't use `--model` with it (the
   models never saw these speeds).
4. Analyse with the system python (`/usr/bin/python3`: the cuda_end venv has no matplotlib), ROS sourced:
   ```bash
   /usr/bin/python3 scripts/dyn_test/analyze_dyn_test.py ~/AL_scripts/dyn_test_MM_DD_HHMM
   ```
   Prints per command the measured turn radius vs the commanded one, the yaw and speed gain in the
   steady part of the hold (the wide-turn check assumes 0.25), the delay `/cmd_vel` -> applied, the
   rate-limiter model error, the position error of each predicted path after 2.5 s and at the end,
   and measured vs predicted clearance. Writes `analysis/summary.csv`, `paths.png` (measured vs
   predicted paths per command) and `gains.png` (yaw gain vs commanded yaw rate per speed / gear).

Output of a session: `bag/` (the trial topics), `commands.csv`, `predictions.pkl`.

Tested 12/04 against `rover_sim` (yaw scale 0.3) + `nav2.launch.py` from the bench install: the
analysis recovered yaw gain 0.30 / speed gain 1.00, lag ~0.07 s, kinematics end errors 0.2-0.55 m.
