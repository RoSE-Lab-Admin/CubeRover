"""
Runs N autonomous exploration trials end-to-end, replacing the manual
4-terminal workflow (repo README, "Each exploration run" section):
  Window 1 (nav2.launch.py)        -> included here, launched once
  Window 2 (gp_explorer_gpu.py)    -> called per-trial by autonomous_trials.py
  Window 3 (waypoint.launch.py)    -> launched per-trial by autonomous_trials.py
  Window 4 (ros2 bag record)       -> started/stopped per-trial by autonomous_trials.py

Usage:
  ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir
  ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir n_trajectories:=10

bag_dir must exist. If it has no `initial_bag` yet, one is collected
automatically by driving to the origin (0,0) first -- see autonomous_trials.py.

Optional online dynamics-model retraining (default off) -- retrains whatever
model is currently deployed (per nav2_param2.yaml's dynamics_mode) on the bags
collected in bag_dir after every trial, and pushes the result into the live
controller via a controller_server lifecycle cycle. See dynamics_retrain.py.
  ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir \\
      retrain_dynamics:=true warm_start:=true retrain_subset:=false

Optional train-from-scratch mode (default off, takes over from retrain_dynamics
if both are set): runs the first from_scratch_n_bootstrap trials under pure
kinematics regardless of what's deployed, then trains a fresh MLP from a blank
init on just that data and keeps updating it every trial after. Weights are
stored per-iteration under bag_dir/from_scratch_weights/ -- the shared deployed
model is never read from or written to. See dynamics_retrain.py / autonomous_trials.py.
  ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir \\
      train_from_scratch:=true from_scratch_n_bootstrap:=5
Add async_training:=true to train each iteration in the background while the
next trial runs (that trial then drives on the model from one trial earlier).
The first async_serial_trials (default 15) trials still train serially.

rviz2 is launched by default (replaces running it manually in a separate
terminal) -- pass start_rviz:=false to skip it.
"""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    bag_dir = LaunchConfiguration('bag_dir').perform(context)
    if not bag_dir:
        raise ValueError(
            "bag_dir is required, e.g.: "
            "ros2 launch nav2_stack autonomous_trials.launch.py bag_dir:=/path/to/bag_dir")

    n_trajectories = LaunchConfiguration('n_trajectories')
    retrain_dynamics = LaunchConfiguration('retrain_dynamics')
    warm_start = LaunchConfiguration('warm_start')
    retrain_subset = LaunchConfiguration('retrain_subset')
    retrain_subset_fraction = LaunchConfiguration('retrain_subset_fraction')
    train_from_scratch = LaunchConfiguration('train_from_scratch')
    from_scratch_n_bootstrap = LaunchConfiguration('from_scratch_n_bootstrap')
    start_rviz = LaunchConfiguration('start_rviz')

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nav2_stack'),
                'launch',
                'nav2.launch.py'
            ])
        ),
    )

    orchestrator_node = Node(
        package='nav2_stack',
        executable='autonomous_trials',
        output='screen',
        arguments=[
            '--bag-dir', bag_dir,
            '--n-trajectories', n_trajectories,
            '--retrain-dynamics', retrain_dynamics,
            '--warm-start', warm_start,
            '--retrain-subset', retrain_subset,
            '--retrain-subset-fraction', retrain_subset_fraction,
            '--train-from-scratch', train_from_scratch,
            '--from-scratch-n-bootstrap', from_scratch_n_bootstrap,
            '--failure-weighting', LaunchConfiguration('failure_weighting'),
            '--symmetry-augmentation', LaunchConfiguration('symmetry_augmentation'),
            '--async-training', LaunchConfiguration('async_training'),
            '--async-serial-trials', LaunchConfiguration('async_serial_trials'),
            '--terrain-nn', LaunchConfiguration('terrain_nn'),
            '--terrain-gp', LaunchConfiguration('terrain_gp'),
            '--waypoint-mode', LaunchConfiguration('waypoint_mode'),
            '--dyn-select', LaunchConfiguration('dyn_select'),
            '--dyn-ratio', LaunchConfiguration('dyn_ratio'),
            '--dyn-block-size', LaunchConfiguration('dyn_block_size'),
            '--dyn-hold-s', LaunchConfiguration('dyn_hold_s'),
            '--dyn-min-radius', LaunchConfiguration('dyn_min_radius'),
            '--bag-check', LaunchConfiguration('bag_check'),
            '--gp-max-path-length', LaunchConfiguration('gp_max_path_length'),
            '--gp-novelty-weight', LaunchConfiguration('gp_novelty_weight'),
            '--nn-history-steps', LaunchConfiguration('nn_history_steps'),
            '--terrain-model', LaunchConfiguration('terrain_model'),
            '--terrain-hparams', LaunchConfiguration('terrain_hparams'),
            '--spiral-drive', LaunchConfiguration('spiral_drive'),
            '--spiral-radius', LaunchConfiguration('spiral_radius'),
            '--spiral-centre-x', LaunchConfiguration('spiral_centre_x'),
            '--spiral-centre-y', LaunchConfiguration('spiral_centre_y'),
            '--lawnmower-spacing', LaunchConfiguration('lawnmower_spacing'),
            '--lawnmower-drive', LaunchConfiguration('lawnmower_drive'),
            '--lawnmower-heading-tolerance', LaunchConfiguration('lawnmower_heading_tolerance'),
            '--lawnmower-relax-after', LaunchConfiguration('lawnmower_relax_after'),
            '--lawnmower-cusp-tolerance', LaunchConfiguration('lawnmower_cusp_tolerance'),
            '--lawnmower-cusp-start-tolerance', LaunchConfiguration('lawnmower_cusp_start_tolerance'),
            '--lawnmower-approach-length', LaunchConfiguration('lawnmower_approach_length'),
            '--lawnmower-clearance', LaunchConfiguration('lawnmower_clearance'),
            '--early-goal-clearance', LaunchConfiguration('early_goal_clearance'),
            '--record-markers', LaunchConfiguration('record_markers'),
            '--record-camera', LaunchConfiguration('record_camera'),
            '--lawnmower-cusp-tail', LaunchConfiguration('lawnmower_cusp_tail'),
            '--lawnmower-cusp-tail-before', LaunchConfiguration('lawnmower_cusp_tail_before'),
            '--lawnmower-momentum-zone', LaunchConfiguration('lawnmower_momentum_zone'),
            '--lawnmower-free-start-reversal', LaunchConfiguration('lawnmower_free_start_reversal'),
            '--path-align', LaunchConfiguration('path_align'),
            '--path-align-weight', LaunchConfiguration('path_align_weight'),
            '--path-drive-align-weight', LaunchConfiguration('path_drive_align_weight'),
            '--lawnmower-path-align', LaunchConfiguration('lawnmower_path_align'),
            '--lawnmower-path-align-weight', LaunchConfiguration('lawnmower_path_align_weight'),
        ],
    )

    # Replaces the "run rviz2 in a separate terminal" step -- bare rviz2, no
    # custom config (matches what was being run manually; there's no .rviz
    # file checked in to load instead).
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        condition=IfCondition(start_rviz),
    )

    return [nav2_launch, orchestrator_node, rviz_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('n_trajectories', default_value='25',
                              description='Number of exploration trials to run'),
        DeclareLaunchArgument('bag_dir', default_value='',
                              description='Directory bags are stored in and loaded from '
                                          '(required)'),
        DeclareLaunchArgument('retrain_dynamics', default_value='false',
                              description='Retrain the deployed dynamics model after every '
                                          'trial and redeploy it live'),
        DeclareLaunchArgument('warm_start', default_value='true',
                              description='Warm-start retraining from currently deployed '
                                          'weights (MLP only; no-op for linear)'),
        DeclareLaunchArgument('retrain_subset', default_value='false',
                              description='Train on a random subset of prior bags + the new '
                                          'trajectory instead of every bag so far'),
        DeclareLaunchArgument('retrain_subset_fraction', default_value='0.3',
                              description='Fraction of prior bags to sample when '
                                          'retrain_subset is true'),
        DeclareLaunchArgument('train_from_scratch', default_value='false',
                              description='Bootstrap under kinematics then train a fresh MLP '
                                          'from scratch, isolated from the shared deployed '
                                          'model -- takes over from retrain_dynamics if both '
                                          'are set'),
        DeclareLaunchArgument('from_scratch_n_bootstrap', default_value='5',
                              description='Number of initial kinematics-only trials before '
                                          'the first from-scratch fit'),
        DeclareLaunchArgument('failure_weighting', default_value='true',
                              description='Weight failed trials x2 and no-progress stretches x3 '
                                          '(cap x5) when retraining the MLP dynamics model'),

        DeclareLaunchArgument('symmetry_augmentation', default_value='false',
                              description='Also train the dynamics model on mirrored copies of '
                                          'the data (left/right, forward/backward)'),
        DeclareLaunchArgument('async_training', default_value='false',
                              description='train_from_scratch only: train in a background '
                                          'process during the next trial instead of between '
                                          'trials; trial i then drives on the model trained '
                                          'through trial i-2'),
        DeclareLaunchArgument('async_serial_trials', default_value='15',
                              description='With async_training: trials 1..N still train '
                                          'serially, async starts at trial N+1'),
        DeclareLaunchArgument('terrain_nn', default_value='false',
                              description='With train_from_scratch or retrain_dynamics: train '
                                          'the terrain MLP (pitch/roll inputs from OptiTrack, '
                                          'lateral output, GP height map for MPPI future '
                                          'steps)'),
        DeclareLaunchArgument('terrain_gp', default_value='false',
                              description='With train_from_scratch: fit kinematics with slip '
                                          'learned from the slope (a second GP: GP height map '
                                          'slope -> linear/angular slip) instead of an MLP'),
        DeclareLaunchArgument('waypoint_mode', default_value='gp',
                              description='gp = information-based goals from gp_explorer_gpu.py; '
                                          'spiral = legs of a spiral, one bag per leg; lawnmower = '
                                          'lanes joined by S-curves, one bag per lane (path mode); '
                                          'gp_dyn = a gp trial, then dyn_ratio dynamics-exploration '
                                          'trajectories (one held [vx, wz] each) in bag dyn_NN; '
                                          'dyn = dynamics-exploration trajectories only, '
                                          'dyn_block_size per trial; gp_novel = gp goals scored by '
                                          'coverage and novelty of the dynamics inputs (gp_novelty_weight)'),
        DeclareLaunchArgument('dyn_select', default_value='cosine',
                              description='waypoint_mode gp_dyn / dyn: cosine (least similar to the '
                                          'NN inputs so far), distance (farthest from them) or random'),
        DeclareLaunchArgument('dyn_ratio', default_value='2',
                              description='waypoint_mode gp_dyn: dynamics trajectories per gp trial'),
        DeclareLaunchArgument('dyn_block_size', default_value='6',
                              description='waypoint_mode dyn: dynamics trajectories per trial / bag'),
        DeclareLaunchArgument('nn_history_steps', default_value='-1',
                              description='past commands in the dynamics NN input for this run (0 = '
                                          'current command only; models trained with it, controller '
                                          'switched at startup). -1 = nav2_param2.yaml (default)'),
        DeclareLaunchArgument('gp_max_path_length', default_value='3.0',
                              description='waypoint_mode gp / gp_dyn: only goals whose planned path '
                                          'is at most this long (m). 3.0 since 12/12; 0 = off'),
        DeclareLaunchArgument('gp_novelty_weight', default_value='0.5',
                              description='waypoint_mode gp_novel: score = (1 - w) x coverage + w x '
                                          'novelty of the dynamics-model inputs along the path, both '
                                          'rescaled 0..1 over the candidates (0.5 = 1:1)'),
        DeclareLaunchArgument('terrain_model', default_value='',
                              description='fixed terrain NN (TorchScript) for the whole run; its '
                                          'ground map starts flat and is rebuilt after every bag '
                                          'from this run only (terrain_map.py). Empty = off'),
        DeclareLaunchArgument('terrain_hparams', default_value='',
                              description='terrain_model: the map GP hyperparameters JSON '
                                          '(terrain_map.py hparams)'),
        DeclareLaunchArgument('bag_check', default_value='true',
                              description='OptiTrack sanity check of the live pose before each '
                                          'trial and of every finished bag; pauses for the operator '
                                          '(ros2 run nav2_stack bag_check_prompt BAG_DIR) if faulty'),
        DeclareLaunchArgument('dyn_min_radius', default_value='0.3',
                              description='waypoint_mode gp_dyn / dyn: tightest commanded turn '
                                          '|vx|/|wz| (m, kinematics radius; real ~4x wider); no '
                                          'turns on the spot'),
        DeclareLaunchArgument('dyn_hold_s', default_value='5.0',
                              description='waypoint_mode gp_dyn / dyn: seconds each command is held'),
        DeclareLaunchArgument('spiral_drive', default_value='path',
                              description='waypoint_mode spiral: path (the leg straight to the '
                                          'controller via FollowPath; default) or waypoints '
                                          '(goal kept ~1.5 m ahead along the leg, planned, the '
                                          'rover keeps moving)'),
        DeclareLaunchArgument('spiral_radius', default_value='1.8',
                              description='waypoint_mode spiral: inner circle radius = tightest '
                                          'turn (m)'),
        DeclareLaunchArgument('lawnmower_spacing', default_value='0.4',
                              description='waypoint_mode lawnmower: distance between lanes (m); '
                                          '0.4 since 12/11 (was 0.8)'),
        DeclareLaunchArgument('lawnmower_drive', default_value='zigzag_heading',
                              description='waypoint_mode lawnmower (default zigzag_heading since '
                                          '11/21, the V6 setup): path (S-curve lanes, path '
                                          'mode), zigzag (one planned goal per trial: the next '
                                          'lane end on the other side, any heading) or '
                                          'zigzag_heading (the same, arriving E-W within '
                                          'lawnmower_heading_tolerance)'),
        DeclareLaunchArgument('lawnmower_heading_tolerance', default_value='20.0',
                              description='lawnmower_drive zigzag_heading: allowed arrival '
                                          'heading off E-W (deg)'),
        DeclareLaunchArgument('lawnmower_relax_after', default_value='20.0',
                              description='lawnmower_drive zigzag_heading: after this many s '
                                          'without progress toward the goal, the arrival-heading '
                                          'rule is dropped for the rest of the trial (logged in '
                                          'heading_relax.csv); <= 0 = off'),
        DeclareLaunchArgument('lawnmower_cusp_start_tolerance', default_value='60.0',
                              description='with lawnmower_cusp_tolerance: reversing the rover right '
                                          'where it is may be up to this many deg off E-W'),
        DeclareLaunchArgument('lawnmower_approach_length', default_value='0.5',
                              description='lawnmower_drive zigzag_heading: the last this many m '
                                          'of every plan stay within lawnmower_heading_tolerance; '
                                          '<= 0 = off'),
        DeclareLaunchArgument('lawnmower_clearance', default_value='0.75',
                              description='waypoint_mode lawnmower: lanes keep at least this far (m) '
                                          'from walls and craters (0.75 since 12/02, was 0.6; '
                                          'changes the lane pattern -- resume a run with the value '
                                          'it started with)'),
        DeclareLaunchArgument('early_goal_clearance', default_value='1.25',
                              description='train_from_scratch + waypoint_mode gp: the last bootstrap '
                                          'trial and the next 3 only take GP goals at least this far '
                                          '(m) from walls and craters (normally 1.0); <= 0 = off'),
        DeclareLaunchArgument('record_markers', default_value='false',
                              description='also record every OptiTrack marker of the rigid body in '
                                          'the trial bags (rigid body -> base_link calibration check)'),
        DeclareLaunchArgument('record_camera', default_value='false',
                              description='also record the front mast camera in the trial bags: '
                                          '/mastcam/front/{color,depth} compressed images + camera_info '
                                          'and the depth->colour extrinsics'),
        DeclareLaunchArgument('lawnmower_cusp_tail', default_value='-1.0',
                              description='lawnmower_drive zigzag / zigzag_heading: override GridBasedCustom '
                                          'cusp_tail_length (m) for the run; < 0 (default) = keep the yaml '
                                          'value (0.25, after gear changes only)'),
        DeclareLaunchArgument('lawnmower_cusp_tail_before', default_value='false',
                              description='with lawnmower_cusp_tail: tail also before a gear change '
                                          '(false = only after it)'),
        DeclareLaunchArgument('lawnmower_momentum_zone', default_value='-1.0',
                              description='lawnmower_drive zigzag / zigzag_heading: override GridBasedCustom '
                                          'momentum_zone_length (m) for the run; < 0 (default) = keep the '
                                          'yaml value (0.4)'),
        DeclareLaunchArgument('lawnmower_free_start_reversal', default_value='false',
                              description='lawnmower_drive zigzag / zigzag_heading: stopping and '
                                          'reversing the moving rover does not count toward the '
                                          '2-gear-change ban (GridBasedCustom free_start_reversal)'),
        DeclareLaunchArgument('path_align', default_value='auto',
                              description='PathAlignCritic: auto (on for gp at path_align_weight, spiral/lawnmower '
                                          'as before) | on | off | alternate (odd trials on, even off); '
                                          'per trial in path_align.csv'),
        DeclareLaunchArgument('path_align_weight', default_value='14.0',
                              description='PathAlignCritic cost_weight for gp trials (auto) and path_align on/off/alternate'),
        DeclareLaunchArgument('path_drive_align_weight', default_value='30.0',
                              description='PathAlignCritic cost_weight for the spiral / lawnmower path drives (auto)'),
        DeclareLaunchArgument('lawnmower_path_align', default_value='true',
                              description='lawnmower_drive zigzag / zigzag_heading: PathAlignCritic '
                                          'on (pulls MPPI back onto the plan); default true (V6)'),
        DeclareLaunchArgument('lawnmower_path_align_weight', default_value='14.0',
                              description='with lawnmower_path_align: PathAlignCritic cost_weight '
                                          '(stock 14; the yaml 30 is for path mode)'),
        DeclareLaunchArgument('lawnmower_cusp_tolerance', default_value='30.0',
                              description='lawnmower_drive zigzag / zigzag_heading: gear changes '
                                          '(three-point turns) only while the rover points '
                                          'within this many deg of E-W; default 30 (V6); < 0 = off'),
        DeclareLaunchArgument('spiral_centre_x', default_value='0.0'),
        DeclareLaunchArgument('spiral_centre_y', default_value='0.0'),
        DeclareLaunchArgument('start_rviz', default_value='true',
                              description='Launch rviz2 alongside everything else (replaces '
                                          'running it manually in a separate terminal)'),
        OpaqueFunction(function=launch_setup),
    ])
