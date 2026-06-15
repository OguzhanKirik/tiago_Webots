#ifndef TIAGOSENSORS_H
#define TIAGOSENSORS_H

#include <array>
#include <string>

#include "sensors/baseTouchSensor.h"
#include "sensors/depthCameraSensor.h"
#include "sensors/imuSensor.h"
#include "sensors/jointStateSensor.h"
#include "sensors/lidarSensor.h"
#include "sensors/rgbCameraSensor.h"
#include "sensors/sonarArraySensor.h"

class TiagoSensors {
 public:
  TiagoSensors() = default;
  ~TiagoSensors() = default;

  bool init(int timeStep) {
    bool ok = true;
    ok &= rgb.init("Astra rgb", timeStep);
    ok &= depth.init("Astra depth", timeStep);
    ok &= lidar.init("Hokuyo URG-04LX-UG01", timeStep);
    ok &= imu.init("inertial unit", "gyro", "accelerometer", timeStep);
    ok &= bumper.init("base_cover_link", timeStep);
    ok &= sonars.init(std::array<std::string, 3>{
        "base_sonar_01_link", "base_sonar_02_link", "base_sonar_03_link"},
        timeStep);
    ok &= joints.init(std::array<std::string, JointStateSensor::kJointSensorCount>{
        "torso_lift_joint_sensor",
        "arm_1_joint_sensor",
        "arm_2_joint_sensor",
        "arm_3_joint_sensor",
        "arm_4_joint_sensor",
        "arm_5_joint_sensor",
        "arm_6_joint_sensor",
        "arm_7_joint_sensor",
        "front left finger joint sensor",
        "front right finger sensor",
        "head_1_joint_sensor",
        "head_2_joint_sensor",
        "wheel_right_joint_sensor",
        "wheel_left_joint_sensor"},
        timeStep);
    isInitialized = ok;
    return ok;
  }

  bool isReady() const { return isInitialized; }

  LidarSensor lidar;
  ImuSensor imu;
  BaseTouchSensor bumper;
  RgbCameraSensor rgb;
  DepthCameraSensor depth;
  SonarArraySensor sonars;
  JointStateSensor joints;

 private:
  bool isInitialized = false;
};

#endif
