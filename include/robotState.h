#ifndef ROBOTSTATE_H
#define ROBOTSTATE_H

struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

struct Velocity2D {
  double linear = 0.0;
  double angular = 0.0;
};

struct ImuState {
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  double angularVelocityX = 0.0;
  double angularVelocityY = 0.0;
  double angularVelocityZ = 0.0;
  double linearAccelerationX = 0.0;
  double linearAccelerationY = 0.0;
  double linearAccelerationZ = 0.0;
};

struct WheelState {
  double leftPosition = 0.0;
  double rightPosition = 0.0;
  double leftVelocity = 0.0;
  double rightVelocity = 0.0;
};

struct RobotState {
  double timestamp = 0.0;
  Pose2D pose;
  Velocity2D velocity;
  ImuState imu;
  WheelState wheels;
};

#endif
