# TODO

## Near Term

1. Implement `WheelOdometry`
   - Read `wheel_left_joint_sensor` and `wheel_right_joint_sensor`
   - Compute incremental motion from wheel encoder values
   - Update planar pose `(x, y, theta)`
   - Update linear and angular velocity

2. Wire `RobotState` into the control loop
   - Keep `RobotState` as the central state container
   - Update wheel state each step
   - Update IMU state each step
   - Store timestamped pose and velocity estimates

3. Clean up `TiagoSensors`
   - Make it a real aggregator over the existing wrapper classes
   - Remove references to nonexistent sensor types
   - Keep wrapper members public, internal state private

## After State Estimation Basics

4. Add a simple state update / estimator layer
   - Combine wheel odometry with IMU yaw and angular velocity
   - Do not jump to UKF/EKF yet
   - Keep the first version simple and observable

5. Implement local mapping
   - Start with a simple occupancy grid
   - Use lidar as the primary mapping sensor
   - Build the map in robot-local or world frame using odometry pose

## Later

6. Improve localization
   - Refine fusion of IMU and wheel odometry
   - Add EKF/UKF only after the basic pipeline is stable

7. Add motion planning / navigation layer
   - Create a controller or navigator layer above `tiago.cpp`
   - Use pose + local map for planning
   - Add local obstacle avoidance first, then more advanced planning
