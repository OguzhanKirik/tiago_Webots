#include "sensors/baseTouchSensor.h"

#include <iostream>
#include <webots/robot.h>

BaseTouchSensor::BaseTouchSensor() : touchTag(0), isInitialized(false) {}

bool BaseTouchSensor::init(const std::string &name, int timeStep) {
  deviceName = name;
  touchTag = wb_robot_get_device(deviceName.c_str());

  if (!touchTag) {
    isInitialized = false;
    std::cout << "[TOUCH] Device not found: " << deviceName << std::endl;
    return false;
  }

  wb_touch_sensor_enable(touchTag, timeStep);
  isInitialized = true;
  logStatus();
  return true;
}

double BaseTouchSensor::getValue() const {
  if (!isInitialized)
    return 0.0;
  return wb_touch_sensor_get_value(touchTag);
}

bool BaseTouchSensor::isPressed() const {
  return getValue() > 0.0;
}

void BaseTouchSensor::logStatus() const {
  if (!isInitialized) {
    std::cout << "[TOUCH] Not initialized" << std::endl;
    return;
  }

  std::cout << "[TOUCH] Initialized: '" << deviceName << "'" << std::endl;
}
