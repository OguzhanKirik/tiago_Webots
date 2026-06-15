#include "sensors/jointStateSensor.h"

#include <iostream>
#include <webots/robot.h>

const std::array<std::string, JointStateSensor::kJointSensorCount> JointStateSensor::kDefaultSensorNames = {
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
    "wheel_left_joint_sensor"};

JointStateSensor::JointStateSensor() : sensorTags{}, isInitialized(false) {
  sensorTags.fill(0);
}

bool JointStateSensor::init(const std::array<std::string, kJointSensorCount> &deviceNames, int timeStep) {
  isInitialized = true;

  for (int i = 0; i < kJointSensorCount; ++i) {
    sensorNames[i] = deviceNames[i];
    sensorTags[i] = wb_robot_get_device(sensorNames[i].c_str());
    if (!sensorTags[i]) {
      isInitialized = false;
      std::cout << "[JOINT] Device not found: " << sensorNames[i] << std::endl;
      continue;
    }
    wb_position_sensor_enable(sensorTags[i], timeStep);
  }

  logStatus();
  return isInitialized;
}

std::array<double, JointStateSensor::kJointSensorCount> JointStateSensor::getValues() const {
  std::array<double, kJointSensorCount> values{};
  if (!isInitialized)
    return values;

  for (int i = 0; i < kJointSensorCount; ++i)
    values[i] = wb_position_sensor_get_value(sensorTags[i]);

  return values;
}

double JointStateSensor::getValue(int index) const {
  if (!isInitialized || index < 0 || index >= kJointSensorCount)
    return 0.0;
  return wb_position_sensor_get_value(sensorTags[index]);
}

void JointStateSensor::logStatus() const {
  if (!isInitialized) {
    std::cout << "[JOINT] Initialization incomplete" << std::endl;
    return;
  }

  std::cout << "[JOINT] Initialized:";
  for (int i = 0; i < kJointSensorCount; ++i)
    std::cout << " '" << sensorNames[i] << "'";
  std::cout << std::endl;
}
