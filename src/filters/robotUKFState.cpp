#include "filters/robotUKFState.h"

#include <cmath>

namespace {
double normalize_angle(double angle) {
  while (angle > M_PI)
    angle -= 2.0 * M_PI;
  while (angle < -M_PI)
    angle += 2.0 * M_PI;
  return angle;
}
}  // namespace

void RobotUKFState::init(const RobotState &robotState, int n_dim, int n_noise_dim) {
  (void)n_dim;

  stateVector = Eigen::VectorXd(kStateDim);
  stateVector << robotState.pose.x, robotState.pose.y, robotState.pose.theta, robotState.velocity.linear,
      robotState.velocity.angular;

  covarianceMatrix = Eigen::MatrixXd::Identity(kStateDim, kStateDim) * kInitialCovarianceVariance;
  predictedSigmaPoints = Eigen::MatrixXd(kStateDim, kNumSigmaPoints);
  weights = Eigen::VectorXd(kNumSigmaPoints);
  processNoiseCovariance = Eigen::MatrixXd::Identity(kStateDim, kStateDim) * kProcessNoiseVariance;
  measurementNoiseCovariance = Eigen::MatrixXd::Zero(n_noise_dim, n_noise_dim);
  if (n_noise_dim >= 2) {
    measurementNoiseCovariance(0, 0) = kYawMeasurementNoiseVariance;
    measurementNoiseCovariance(1, 1) = kAngularVelocityMeasurementNoiseVariance;
  }

  weights.fill(1.0 / (2.0 * (kStateDim + kLambda)));
  weights(0) = kLambda / (kStateDim + kLambda);
}

Eigen::MatrixXd RobotUKFState::generateSigmaPoints() {
  Eigen::LLT<Eigen::MatrixXd> llt_of_p(covarianceMatrix);
  if (llt_of_p.info() == Eigen::NumericalIssue) {
    covarianceMatrix += Eigen::MatrixXd::Identity(kStateDim, kStateDim) * kNumericalStabilityEpsilon;
    llt_of_p.compute(covarianceMatrix);
  }

  const Eigen::MatrixXd l = llt_of_p.matrixL();
  Eigen::MatrixXd sigmaPoints(kStateDim, kNumSigmaPoints);
  sigmaPoints.col(0) = stateVector;

  const double spread = std::sqrt(kStateDim + kLambda);
  for (int i = 0; i < kStateDim; ++i) {
    sigmaPoints.col(i + 1) = stateVector + spread * l.col(i);
    sigmaPoints.col(i + 1 + kStateDim) = stateVector - spread * l.col(i);
  }
  return sigmaPoints;
}

void RobotUKFState::propagateSigmaPoints(const Eigen::MatrixXd &sigmaPoints, double dt) {
  for (int i = 0; i < kNumSigmaPoints; ++i) {
    const double theta = sigmaPoints(2, i);
    const double linearVelocity = sigmaPoints(3, i);
    const double angularVelocity = sigmaPoints(4, i);

    const double midTheta = theta + (angularVelocity * dt * 0.5);
    predictedSigmaPoints(0, i) = sigmaPoints(0, i) + linearVelocity * std::cos(midTheta) * dt;
    predictedSigmaPoints(1, i) = sigmaPoints(1, i) + linearVelocity * std::sin(midTheta) * dt;
    predictedSigmaPoints(2, i) = normalize_angle(theta + angularVelocity * dt);
    predictedSigmaPoints(3, i) = linearVelocity;
    predictedSigmaPoints(4, i) = angularVelocity;
  }
}

Eigen::VectorXd RobotUKFState::computeMeasurementPrediction(Eigen::MatrixXd &zsig) {
  for (int i = 0; i < kNumSigmaPoints; ++i) {
    zsig(0, i) = predictedSigmaPoints(2, i);
    zsig(1, i) = predictedSigmaPoints(4, i);
  }

  Eigen::VectorXd zPred = Eigen::VectorXd::Zero(2);
  for (int i = 0; i < kNumSigmaPoints; ++i)
    zPred += weights(i) * zsig.col(i);

  zPred(0) = normalize_angle(zPred(0));
  return zPred;
}

void RobotUKFState::updateRobotState(RobotState &robotState) const {
  robotState.pose.x = stateVector(0);
  robotState.pose.y = stateVector(1);
  robotState.pose.theta = stateVector(2);
  robotState.velocity.linear = stateVector(3);
  robotState.velocity.angular = stateVector(4);
}
