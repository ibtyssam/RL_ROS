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
- Status: Cartographer runs in Gazebo and publishes map -> odom. The estimated pose (map -> base_footprint) is available; its error against the Gazebo pose is still to be measured.

## Test scripts

`turtlebot3_dqn/tools/` contains the scripts used to compare the estimated pose with the Gazebo pose.

## Run (current method)

    export TURTLEBOT3_MODEL=burger
    roslaunch turtlebot3_dqn turtlebot3_environment.launch stage:=3
    roslaunch turtlebot3_dqn localization.launch
