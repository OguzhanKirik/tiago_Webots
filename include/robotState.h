#ifndef ROBOTSTATE_H
#define ROBOTSTATE_H

#include <array>
#include "Eigen/Dense"
#include <cmath>

#include "sensors/jointStateSensor.h"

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

struct JointState {
  std::array<double, JointStateSensor::kJointSensorCount> positions{};
};

struct ExternalObservations {
  Pose2D gpsPose;
  Pose2D lidarPose;
  bool hasGps = false;
  bool hasLidar = false;
};

struct RobotState {
  double timestamp = 0.0;
  Pose2D pose;
  Velocity2D velocity;
  ImuState imu;
  WheelState wheels;
  JointState joints;
  ExternalObservations observations;
};

class RobotEKFState {
 public:
  Eigen::VectorXd stateVector; // [x, y, theta, v, omega]
  Eigen::MatrixXd covarianceMatrix; // 5x5 Uncertainty of the state estimate 
  Eigen::MatrixXd processNoiseCovariance; // 5x5 Uncertainty in the process model
  Eigen::MatrixXd measurementNoiseCovariance; // Measurement noise (dimension depends on sensor)
  Eigen::VectorXd measurementVector; // Measurement vector (dimension depends on sensor)

  static constexpr double initialCovarianceVariance = 0.1;
  static constexpr double processNoiseVariance = 0.01;
  // Noise covariance
  static constexpr double yawMeasurementNoiseVariance = 0.05;
  static constexpr double angularVelocityMeasurementNoiseVariance = 0.05;
  static constexpr double numericalStabilityEpsilon = 1e-6;

  void init(const RobotState& robotState, int n_dim, int n_noise_dim){
    stateVector = Eigen::VectorXd(n_dim);  // [x, y, theta, v, omega]
    stateVector << robotState.pose.x, robotState.pose.y, robotState.pose.theta, robotState.velocity.linear,
        robotState.velocity.angular;
    covarianceMatrix =
        Eigen::MatrixXd::Identity(n_dim, n_dim) * initialCovarianceVariance;
    processNoiseCovariance =
        Eigen::MatrixXd::Identity(n_dim, n_dim) * processNoiseVariance;
    measurementNoiseCovariance = Eigen::MatrixXd::Zero(n_noise_dim, n_noise_dim);
    measurementNoiseCovariance(0, 0) = yawMeasurementNoiseVariance;
    measurementNoiseCovariance(1, 1) = angularVelocityMeasurementNoiseVariance;
  }
};


#endif
