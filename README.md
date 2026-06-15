# TIAGo Webots Controller

This controller runs the TIAGo robot in Webots with:

- keyboard base control
- Robotiq gripper support
- grouped sensor initialization through `TiagoSensors`
- wheel odometry state estimation
- optional `EKF` or `UKF` based fusion with IMU data

## Build

```bash
cmake -S . -B build
cmake --build build
```

## Run

Load the corresponding TIAGo world in Webots and use this controller.

Keyboard controls:

- arrow keys: drive the base
- `G`: open gripper
- `H`: close gripper
- `J`: stop gripper

## Estimator Modes

Estimator selection is set in [tiago.cpp](/Applications/Webots.app/Contents/projects/robots/pal_robotics/tiago/controllers/tiago_robotiq_grippers_cpp/tiago.cpp):

- `EstimatorMode::WheelOdometry`
- `EstimatorMode::Ekf`
- `EstimatorMode::Ukf`

Current estimator flow:

- wheel odometry provides motion prediction from wheel encoders
- IMU provides yaw and yaw-rate measurements for EKF/UKF correction
