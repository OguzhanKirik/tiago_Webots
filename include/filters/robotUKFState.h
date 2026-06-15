#ifndef ROBOT_UKF_STATE_H
#define ROBOT_UKF_STATE_H

#include "Eigen/Dense"
#include "robotState.h"

class RobotUKFState {
 public:
  RobotUKFState() = default;
  ~RobotUKFState() = default;

  void init(const RobotState &robotState, int n_dim, int n_noise_dim);
  
  //Predict Sstage
  Eigen::MatrixXd generateSigmaPoints();
  void propagateSigmaPoints(const Eigen::MatrixXd &sigmaPoints, double dt);
  Eigen::VectorXd computeMeasurementPrediction(Eigen::MatrixXd &zsig);
  
  
  void updateRobotState(RobotState &robotState) const;



  
  Eigen::VectorXd stateVector;           // [x, y, theta, v, omega]
  Eigen::MatrixXd covarianceMatrix;      // 5x5 uncertainty of the state estimate
  Eigen::MatrixXd predictedSigmaPoints;  // propagated sigma points
  Eigen::VectorXd weights;               // sigma point weights
  Eigen::MatrixXd processNoiseCovariance;
  Eigen::MatrixXd measurementNoiseCovariance;
  Eigen::VectorXd measurementVector;
  static constexpr int kStateDim = 5;
  static constexpr int kNumSigmaPoints = 2 * kStateDim + 1;
  static constexpr double kLambda = 3.0 - kStateDim;


 private:
  static constexpr double kInitialCovarianceVariance = 0.1;
  static constexpr double kNumericalStabilityEpsilon = 1e-6;
  static constexpr double kProcessNoiseVariance = 0.01;
  static constexpr double kYawMeasurementNoiseVariance = 0.05;
  static constexpr double kAngularVelocityMeasurementNoiseVariance = 0.05;


};

#endif // ROBOT_UKF_STATE_H
