# DQN navigation with estimated pose (TurtleBot3 Burger, Stage 3)

This repository is a fork of ROBOTIS `turtlebot3_machine_learning` (ROS Noetic).
It replaces the simulator's ground-truth pose in the DQN by a pose estimated with SLAM and localization.

## Current method (configuration 1)

- Mapping: ROBOTIS `turtlebot3_slam` with gmapping, default parameters, Stage 3 arena without the moving cylinders. Map in `turtlebot3_dqn/maps/`.
- Localization: map server, robot state publisher and AMCL on the saved map (`turtlebot3_dqn/launch/localization.launch`).
- Odometry comes from the wheel encoders (`odometrySource = encoder`).
- At each episode reset, the pose is set to (0, 0, 0), an AMCL update is forced, and `/gazebo/reset_world` is used (`reset_simulation` rewinds the clock and stops AMCL).
- The 360-reading scan is reduced to the 24 angles expected by the trained network.

## Measured localization error (vs. Gazebo pose)

- Reset test: 4 to 11 mm and under 0.5 degrees after five resets.
- Random driving: 4.0 cm / 6.9 degrees (static cylinders), 6.1 cm / 11.6 degrees (rotating cylinders).
- Trained network on the estimated pose: 21 cm / 19 degrees mean over 10 episodes.

## Work in progress: Cartographer

- Config and launch for simulation: `turtlebot3_dqn/config/turtlebot3_lds_2d_sim.lua` and `turtlebot3_dqn/launch/cartographer_sim.launch`.
- In Gazebo the IMU frame is `base_footprint`, so the tracking frame is set to `base_footprint` (the default `imu_link` crashed Cartographer).
- Status: Cartographer runs in Gazebo and publishes map -> odom. Its error against the Gazebo pose has been measured in simulation (see "Cartographer results" below). It has not been tested with the full DQN over many episodes or on the real robot.

## Test scripts

`turtlebot3_dqn/tools/` and `carto_tests/` contain the scripts used to compare the estimated pose with the Gazebo pose. `carto_tests/results/` holds the outputs of the Cartographer runs.

## Run (current method)

    export TURTLEBOT3_MODEL=burger
    roslaunch turtlebot3_dqn turtlebot3_environment.launch stage:=3
    roslaunch turtlebot3_dqn localization.launch

## Progress log (3 December 2026)

### Cartographer setup
- Built from source on ROS Noetic (separate workspace), Burger model, Stage 3.
- Default config crashed at startup (IMU frame is `base_footprint` in Gazebo, config tracks `imu_link`). Fixed in `config/turtlebot3_lds_2d_sim.lua`.
- `move_base` removed from `launch/cartographer_sim.launch`, so only the DQN publishes on `/cmd_vel`.

### Accuracy against the Gazebo pose (`tools/track_check3.py`, no cylinders)
| Test | Result |
|---|---|
| At rest after startup | about 2 mm, 1 degree |
| One short trajectory (0.36 m, 67 degree turn) | max 2.7 cm and 3.3 degrees |

This is a single short run and a maximum, not a mean. It is not comparable with the AMCL means (4.0 cm / 6.9 degrees) yet.

### Episode reset (`tools/carto_reset_test2.py`, no cylinders, one run)
| Step | Error (Cartographer vs Gazebo) |
|---|---|
| 1. Before reset, after driving | 0.5 cm, 1.0 degree |
| 2. Robot moved back to (0, 0), Cartographer not restarted | 27 cm, 90.9 degrees |
| 3. After `finish_trajectory` + `start_trajectory` at (0, 0, 0) | 0.2 cm, 0.3 degrees |

Without restarting the trajectory, Cartographer keeps its old pose after the robot is moved. Restarting it at the start pose fixes this.
`gazebo/reset_world` did not always put the robot at the origin in these tests, so the reset places it explicitly with `set_model_state`.

### Code changes in `environment_stage_3.py` (opt-in through environment variables)
- `LOCALIZER=carto`: at each reset, place the robot at (0, 0), finish the active trajectory, start a new one at (0, 0, 0). Default is unchanged (AMCL).
- `SAFE_DIST=<m>`: ends the episode when the minimum of the full 360-reading scan is below this distance. Default 0 (off). The current hard-coded threshold is 0.13 m, measured from the lidar.

### Not done yet
- Longer runs with rotating cylinders and means over several runs.
- Slow lap back to the start (loop closure).
- DQN evaluation with Cartographer (3-episode test started, results pending).
- Localization error compensation in the reward.
- Comparison of the three configurations.

## Cartographer results (simulation)

Stage 3, Burger, error against the Gazebo pose. Values are maxima over each run unless stated otherwise. There are one or two runs per case, so the results are indicative only. Scripts and raw outputs are in `carto_tests/`.

- Reset: after finishing the trajectory and starting a new one at (0, 0, 0) with the `finish_trajectory` and `start_trajectory` services, the error was 0.4 cm and 0.1 degrees two seconds after the restart (one run). With `reset_world` alone, Cartographer keeps its old pose.
- Slow circle (0.1 m/s, 0.3 rad/s, 45 s): no cylinders 4.2 cm and 5.1 degrees; static cylinders 6.6 cm and 9.5 degrees, then 6.3 cm and 9.3 degrees, with no contact.
- DQN speeds (0.15 m/s, 0.75 rad/s), rotating cylinders, no contact: with the IMU 8.1 cm and 25.0 degrees; without the IMU 6.6 cm and 20.8 degrees.
- Synchronized measurement (`carto_tests/sync_check.py`, Gazebo pose and TF pose at the same simulated time): run9 had a mean of 6.3 cm and 12.8 degrees (maximum 15.7 cm and 40.3 degrees); run10 had a mean of 2.7 cm and 7.8 degrees (maximum 7.6 cm and 24.1 degrees). The heading error is almost always on the same side (mean signed +12.7 and +7.8 degrees). With the robot stopped, the error is about 1 cm and 1 degree.

- DQN with Cartographer (`LOCALIZER=carto`, trained network, no exploration), 2 episodes: mean 29.9 cm and 54.7 degrees (maximum 82.9 cm and 124.1 degrees) in the first, 11.9 cm and 21.6 degrees (maximum 23.7 cm and 54.6 degrees) in the second. Both ended by timeout at about 500 steps without reaching a goal.

Open points: the cause of the heading bias in fast turns (it is not the IMU), the large errors in the DQN run with Cartographer, a longer DQN test with `LOCALIZER=carto`, and the real robot.

To measure the error while the robot drives: `python3 carto_tests/sync_check.py 38`.
