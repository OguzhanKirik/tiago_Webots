#include "sensors/lidarSensor.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <webots/robot.h>

LidarSensor::LidarSensor()
    : lidarTag(0),
      isInitialized(false),
      horizontalResolution(0),
      numberOfLayers(0),
      minRange(0.0),
      maxRange(0.0) {}

LidarSensor::~LidarSensor() = default;

bool LidarSensor::init(const std::string &name, int timeStep) {
  return init(wb_robot_get_device(name.c_str()), name, timeStep);
}

bool LidarSensor::init(WbDeviceTag tag, const std::string &name, int timeStep) {
  lidarTag = tag;
  deviceName = name;

  if (!lidarTag) {
    isInitialized = false;
    std::cout << "[LIDAR] Device not found: " << deviceName << std::endl;
    return false;
  }

  wb_lidar_enable(lidarTag, timeStep);
  horizontalResolution = wb_lidar_get_horizontal_resolution(lidarTag);
  numberOfLayers = wb_lidar_get_number_of_layers(lidarTag);
  minRange = wb_lidar_get_min_range(lidarTag);
  maxRange = wb_lidar_get_max_range(lidarTag);
  isInitialized = true;

  logStatus();
  return true;
}

const float *LidarSensor::getRangeImage() const {
  if (!isInitialized)
    return nullptr;
  return wb_lidar_get_range_image(lidarTag);
}

int LidarSensor::getHorizontalResolution() const {
  return horizontalResolution;
}

int LidarSensor::getNumberOfLayers() const {
  return numberOfLayers;
}

float LidarSensor::getMinDistance() const {
  if (!isInitialized)
    return std::numeric_limits<float>::infinity();

  const float *ranges = getRangeImage();
  if (!ranges || horizontalResolution <= 0)
    return std::numeric_limits<float>::infinity();

  float minDistance = std::numeric_limits<float>::infinity();
  const int pointCount = horizontalResolution * std::max(numberOfLayers, 1);
  for (int i = 0; i < pointCount; ++i) {
    const float range = ranges[i];
    if (std::isfinite(range) && range >= minRange && range <= maxRange)
      minDistance = std::min(minDistance, range);
  }
  return minDistance;
}

bool LidarSensor::hasObstacleWithin(float threshold) const {
  return getMinDistance() < threshold;
}

void LidarSensor::logStatus() const {
  if (!isInitialized) {
    std::cout << "[LIDAR] Not initialized" << std::endl;
    return;
  }

  std::cout << "[LIDAR] Initialized: " << deviceName
            << " | resolution=" << horizontalResolution
            << " | layers=" << numberOfLayers
            << " | range=[" << minRange << ", " << maxRange << "]" << std::endl;
}
