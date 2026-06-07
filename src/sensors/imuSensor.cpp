#include "sensors/imuSensor.h"

#include <iostream>
#include <webots/robot.h>

ImuSensor::ImuSensor()
    : inertialUnitTag(0),
      gyroTag(0),
      accelerometerTag(0),
      isInitialized(false) {}

bool ImuSensor::init(const std::string &inertialUnitDeviceName, const std::string &gyroDeviceName,
                     const std::string &accelerometerDeviceName, int timeStep) {
  inertialUnitName = inertialUnitDeviceName;
  gyroName = gyroDeviceName;
  accelerometerName = accelerometerDeviceName;

  inertialUnitTag = wb_robot_get_device(inertialUnitName.c_str());
  gyroTag = wb_robot_get_device(gyroName.c_str());
  accelerometerTag = wb_robot_get_device(accelerometerName.c_str());

  if (!inertialUnitTag || !gyroTag || !accelerometerTag) {
    isInitialized = false;
    std::cout << "[IMU] Initialization failed:";
    if (!inertialUnitTag)
      std::cout << " missing inertial unit '" << inertialUnitName << "'";
    if (!gyroTag)
      std::cout << " missing gyro '" << gyroName << "'";
    if (!accelerometerTag)
      std::cout << " missing accelerometer '" << accelerometerName << "'";
    std::cout << std::endl;
    return false;
  }

  wb_inertial_unit_enable(inertialUnitTag, timeStep);
  wb_gyro_enable(gyroTag, timeStep);
  wb_accelerometer_enable(accelerometerTag, timeStep);
  isInitialized = true;

  logStatus();
  return true;
}

const double *ImuSensor::getRollPitchYaw() const {
  if (!isInitialized)
    return nullptr;
  return wb_inertial_unit_get_roll_pitch_yaw(inertialUnitTag);
}

const double *ImuSensor::getQuaternion() const {
  if (!isInitialized)
    return nullptr;
  return wb_inertial_unit_get_quaternion(inertialUnitTag);
}

const double *ImuSensor::getAngularVelocity() const {
  if (!isInitialized)
    return nullptr;
  return wb_gyro_get_values(gyroTag);
}

const double *ImuSensor::getLinearAcceleration() const {
  if (!isInitialized)
    return nullptr;
  return wb_accelerometer_get_values(accelerometerTag);
}

double ImuSensor::getRoll() const {
  const double *rpy = getRollPitchYaw();
  return rpy ? rpy[0] : 0.0;
}

void ImuSensor::logStatus() const {
  if (!isInitialized) {
    std::cout << "[IMU] Not initialized" << std::endl;
    return;
  }

  std::cout << "[IMU] Initialized:"
            << " inertial_unit='" << inertialUnitName << "'"
            << " gyro='" << gyroName << "'"
            << " accelerometer='" << accelerometerName << "'" << std::endl;
}
