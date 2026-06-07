#include "sensors/sonarArraySensor.h"

#include <algorithm>
#include <iostream>
#include <limits>
#include <webots/robot.h>

SonarArraySensor::SonarArraySensor() : sonarTags{0, 0, 0}, isInitialized(false) {}

bool SonarArraySensor::init(const std::array<std::string, kSensorCount> &deviceNames, int timeStep) {
  isInitialized = true;

  for (int i = 0; i < kSensorCount; ++i) {
    sonarNames[i] = deviceNames[i];
    sonarTags[i] = wb_robot_get_device(sonarNames[i].c_str());
    if (!sonarTags[i]) {
      isInitialized = false;
      std::cout << "[SONAR] Device not found: " << sonarNames[i] << std::endl;
      continue;
    }
    wb_distance_sensor_enable(sonarTags[i], timeStep);
  }

  logStatus();
  return isInitialized;
}

std::array<double, SonarArraySensor::kSensorCount> SonarArraySensor::getValues() const {
  std::array<double, kSensorCount> values{};
  if (!isInitialized)
    return values;

  for (int i = 0; i < kSensorCount; ++i)
    values[i] = wb_distance_sensor_get_value(sonarTags[i]);

  return values;
}

double SonarArraySensor::getMinValue() const {
  if (!isInitialized)
    return 0.0;

  const auto values = getValues();
  return *std::min_element(values.begin(), values.end());
}

bool SonarArraySensor::hasObstacleWithin(double threshold) const {
  if (!isInitialized)
    return false;

  for (int i = 0; i < kSensorCount; ++i) {
    const double value = wb_distance_sensor_get_value(sonarTags[i]);
    if (value > threshold)
      return true;
  }
  return false;
}

void SonarArraySensor::logStatus() const {
  if (!isInitialized) {
    std::cout << "[SONAR] Initialization incomplete" << std::endl;
    return;
  }

  std::cout << "[SONAR] Initialized:";
  for (int i = 0; i < kSensorCount; ++i)
    std::cout << " '" << sonarNames[i] << "'";
  std::cout << std::endl;
}
