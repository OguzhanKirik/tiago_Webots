#include "robotStateEstimator.h"

namespace {
double normalize_angle(double angle) {
  while (angle > M_PI)
    angle -= 2.0 * M_PI;
  while (angle < -M_PI)
    angle += 2.0 * M_PI;
  return angle;
}
}  // namespace

RobotStateEstimator::RobotStateEstimator() = default;

bool RobotStateEstimator::init(int timeStep) {
  const bool odometryInitialized =
      wheelOdometry.init(WheelOdometry::kWheelRadius, WheelOdometry::kWheelBase);
  const bool jointsInitialized = jointStateSensor.init(JointStateSensor::kDefaultSensorNames, timeStep);
  return odometryInitialized && jointsInitialized;
}

void RobotStateEstimator::resetFromSensors() {
  if (!jointStateSensor.isReady())
    return;

  const auto jointValues = jointStateSensor.getValues();
  wheelOdometry.reset(jointValues[JointStateSensor::kLeftWheelJointIndex],
                      jointValues[JointStateSensor::kRightWheelJointIndex]);
  previousTime = 0.0;
  isEKFInitialized = false;
  isUKFInitialized = false;
}

bool RobotStateEstimator::update(RobotState &robotState, double currentTime) {
  if (!jointStateSensor.isReady())
    return false;

  if (previousTime == 0.0)
    previousTime = currentTime;

  const double dt = currentTime - previousTime;
  previousTime = currentTime;
  robotState.timestamp = currentTime;

  const auto jointValues = jointStateSensor.getValues();
  robotState.joints.positions = jointValues;

  const double leftWheelPos = jointValues[JointStateSensor::kLeftWheelJointIndex];
  const double rightWheelPos = jointValues[JointStateSensor::kRightWheelJointIndex];

  return updateWithWheelOdometry(robotState, leftWheelPos, rightWheelPos, dt);
}

bool RobotStateEstimator::updateWithWheelOdometry(RobotState &robotState,
                                                  double leftWheelPos,
                                                  double rightWheelPos,
                                                  double dt) {
  robotState.wheels.leftPosition = leftWheelPos;
  robotState.wheels.rightPosition = rightWheelPos;

  if (!wheelOdometry.update(leftWheelPos, rightWheelPos, dt))
    return false;

  robotState.pose.x = wheelOdometry.getX();
  robotState.pose.y = wheelOdometry.getY();
  robotState.pose.theta = wheelOdometry.getTheta();
  robotState.velocity.linear = wheelOdometry.getLinearVelocity();
  robotState.velocity.angular = wheelOdometry.getAngularVelocity();
  return true;
}

void RobotStateEstimator::reset(double leftWheelPos, double rightWheelPos) {
  wheelOdometry.reset(leftWheelPos, rightWheelPos);
  previousTime = 0.0;
  isEKFInitialized = false;
  isUKFInitialized = false;
}

bool RobotStateEstimator::updateWithEkf(RobotState &robotState, double dt) {
  if (dt <= 0.0)
    return false;

  if (!isEKFInitialized) {
    // ekfState.stateVector = Eigen::VectorXd(5);  // [x, y, theta, v, omega]
    // ekfState.stateVector << robotState.pose.x, robotState.pose.y, robotState.pose.theta, robotState.velocity.linear,
    //     robotState.velocity.angular;
    // ekfState.covarianceMatrix =
    //     Eigen::MatrixXd::Identity(5, 5) * ekfConfig.initialCovarianceVariance;
    // ekfState.processNoiseCovariance =
    //     Eigen::MatrixXd::Identity(5, 5) * ekfConfig.processNoiseVariance;
    // ekfState.measurementNoiseCovariance = Eigen::MatrixXd::Zero(2, 2);
    // ekfState.measurementNoiseCovariance(0, 0) = ekfConfig.yawMeasurementNoiseVariance;
    // ekfState.measurementNoiseCovariance(1, 1) = ekfConfig.angularVelocityMeasurementNoiseVariance;
    ekfState.init(robotState, 5, 2);
    isEKFInitialized = true;
  }

  const double theta = ekfState.stateVector(2);
  const double linearVelocity = robotState.velocity.linear;
  const double angularVelocity = robotState.velocity.angular;

  // Prediction state step.
  ekfState.stateVector(0) += linearVelocity * cos(theta) * dt;
  ekfState.stateVector(1) += linearVelocity * sin(theta) * dt;
  ekfState.stateVector(2) = normalize_angle(ekfState.stateVector(2) + angularVelocity * dt);
  ekfState.stateVector(3) = linearVelocity;
  ekfState.stateVector(4) = angularVelocity;

  // Prediction covariance step: P = F * P * F^T + Q
  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(5, 5);
  F(0, 2) = -linearVelocity * sin(theta) * dt;
  F(0, 3) = cos(theta) * dt;
  F(1, 2) = linearVelocity * cos(theta) * dt;
  F(1, 3) = sin(theta) * dt;
  F(2, 4) = dt;
  ekfState.covarianceMatrix =
      F * ekfState.covarianceMatrix * F.transpose() + ekfState.processNoiseCovariance;

  // IMU correction step using yaw and angular velocity.
  ekfState.measurementVector = Eigen::VectorXd(2);
  ekfState.measurementVector(0) = robotState.imu.yaw;
  ekfState.measurementVector(1) = robotState.imu.angularVelocityZ;

  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2, 5);
  H(0, 2) = 1.0;
  H(1, 4) = 1.0;

  Eigen::VectorXd zPred = H * ekfState.stateVector;
  Eigen::VectorXd innovation = ekfState.measurementVector - zPred;
  innovation(0) = normalize_angle(innovation(0));
  // S = H P H^T + R
  //p = predcited state uncertainty, R measruemt uncertainly
  // S = uncertainy of the innovation(residual)
  Eigen::MatrixXd S = H * ekfState.covarianceMatrix * H.transpose() + ekfState.measurementNoiseCovariance;

  // Kalman Gain K = Tc * S^-1. 
  // In EKF, Cross-Covariance (Tc) is analytically P * H^T.
  Eigen::MatrixXd K = (ekfState.covarianceMatrix * H.transpose()) * S.ldlt().solve(Eigen::MatrixXd::Identity(2, 2));

  ekfState.stateVector += K * innovation;
  ekfState.stateVector(2) = normalize_angle(ekfState.stateVector(2));
    ekfState.covarianceMatrix = (Eigen::MatrixXd::Identity(5, 5) - K * H) * ekfState.covarianceMatrix;

    robotState.pose.x = ekfState.stateVector(0);
    robotState.pose.y = ekfState.stateVector(1);
    robotState.pose.theta = ekfState.stateVector(2);
    robotState.velocity.linear = ekfState.stateVector(3);
    robotState.velocity.angular = ekfState.stateVector(4);
  return true;
}

bool RobotStateEstimator::runUkf(RobotState &robotState, double dt) {
  if (dt <= 0.0)
    return false;
  if (!jointStateSensor.isReady())
    return false;

  const auto jointValues = jointStateSensor.getValues();
  robotState.joints.positions = jointValues;

  const double leftWheelPos = jointValues[JointStateSensor::kLeftWheelJointIndex];
  const double rightWheelPos = jointValues[JointStateSensor::kRightWheelJointIndex];
  if (!updateWithWheelOdometry(robotState, leftWheelPos, rightWheelPos, dt))
    return false;

  if (!isUKFInitialized) {
    ukfState.init(robotState, RobotUKFState::kStateDim, 2);
    isUKFInitialized = true;
  }

  if (!predictUkf(robotState, dt))
    return false;
  if (!updateUkfWithImu(robotState))
    return false;
  if (!updateUkfWithLidar(robotState))
    return false;

  ukfState.updateRobotState(robotState);
  return true;
}

bool RobotStateEstimator::predictUKF(RobotState &robotState, double dt) {
  (void)robotState;
  if (dt <= 0.0)
    return false;

  // Generate sigma points from the current state estimate.
  Eigen::MatrixXd sigmaPoints = ukfState.generateSigmaPoints();

  // Propagate sigma points through the motion model.
  ukfState.propagateSigmaPoints(sigmaPoints, dt);

  // Recover the predicted state mean from the propagated sigma points.
  ukfState.stateVector.setZero();
  for (int i = 0; i < RobotUKFState::kNumSigmaPoints; ++i)
    ukfState.stateVector += ukfState.weights(i) * ukfState.predictedSigmaPoints.col(i);
  ukfState.stateVector(2) = normalize_angle(ukfState.stateVector(2));

  // Recover the predicted covariance and add process noise.
  ukfState.covarianceMatrix.setZero();
  for (int i = 0; i < RobotUKFState::kNumSigmaPoints; ++i) {
    Eigen::VectorXd diff = ukfState.predictedSigmaPoints.col(i) - ukfState.stateVector;
    diff(2) = normalize_angle(diff(2));
    ukfState.covarianceMatrix += ukfState.weights(i) * diff * diff.transpose();
  }
  ukfState.covarianceMatrix += ukfState.processNoiseCovariance;
  return true;
}

bool RobotStateEstimator::updateUKFWithImu(RobotState &robotState) {
  // Predict the IMU measurement [yaw, yaw_rate] from each sigma point.
  Eigen::MatrixXd zsig(2, RobotUKFState::kNumSigmaPoints);
  Eigen::VectorXd zPred = ukfState.computeMeasurementPrediction(zsig);

  // Build innovation covariance and state-measurement cross covariance.
  Eigen::MatrixXd S = Eigen::MatrixXd::Zero(2, 2);
  Eigen::MatrixXd Tc = Eigen::MatrixXd::Zero(RobotUKFState::kStateDim, 2);
  for (int i = 0; i < RobotUKFState::kNumSigmaPoints; ++i) {
    Eigen::VectorXd zDiff = zsig.col(i) - zPred;
    zDiff(0) = normalize_angle(zDiff(0));

    Eigen::VectorXd xDiff = ukfState.predictedSigmaPoints.col(i) - ukfState.stateVector;
    xDiff(2) = normalize_angle(xDiff(2));

    S += ukfState.weights(i) * zDiff * zDiff.transpose();
    Tc += ukfState.weights(i) * xDiff * zDiff.transpose();
  }
  S += ukfState.measurementNoiseCovariance;

  // Apply the IMU correction using the Kalman gain.
  Eigen::MatrixXd K = Tc * S.ldlt().solve(Eigen::MatrixXd::Identity(2, 2));
  Eigen::VectorXd z(2);
  z(0) = robotState.imu.yaw;
  z(1) = robotState.imu.angularVelocityZ;

  Eigen::VectorXd zDiff = z - zPred;
  zDiff(0) = normalize_angle(zDiff(0));

  ukfState.stateVector += K * zDiff;
  ukfState.stateVector(2) = normalize_angle(ukfState.stateVector(2));
  ukfState.covarianceMatrix -= K * S * K.transpose();
  return true;
}

bool RobotStateEstimator::updateUKFWithLidar(RobotState &robotState) {
  (void)robotState;
  return true;
}



