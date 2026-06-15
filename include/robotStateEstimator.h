#ifndef ROBOTSTATEESTIMATOR_H
#define ROBOTSTATEESTIMATOR_H

#include "robotState.h"
#include "wheelOdometry.h"
#include "sensors/jointStateSensor.h"
#include "filters/robotUKFState.h"

class RobotStateEstimator {
 public:
  RobotStateEstimator();
  ~RobotStateEstimator() = default;

  bool init(int timeStep);
  void reset(double leftWheelPos, double rightWheelPos);
  bool isReady() const { return wheelOdometry.isReady() && jointStateSensor.isReady(); }
  void resetFromSensors();
  
  bool update(RobotState &robotState, double currentTime);
  bool updateWithWheelOdometry(RobotState &robotState, double leftWheelPos, double rightWheelPos, double dt);

  // The EKF now accepts IMU data (via robotState) and optional absolute measurements
  bool updateWithEkf(RobotState &robotState, double dt);

  bool runUkf(RobotState &robotState, double dt);
  bool predictUKF(RobotState &robotState, double dt);
  bool updateUKFWithImu(RobotState &robotState);
  bool updateUKFWithLidar(RobotState &robotState);

 private:

  WheelOdometry wheelOdometry;
  JointStateSensor jointStateSensor;
  double previousTime = 0.0;

  //EkfConfig ekfConfig;
  RobotEKFState ekfState; // State for EKF estimation
  bool isEKFInitialized = false;


  //UKFConfig ukfConfig;
  bool isUKFInitialized = false;
  RobotUKFState ukfState; // State for UKF estimation

};

#endif // ROBOTSTATEESTIMATOR_H
