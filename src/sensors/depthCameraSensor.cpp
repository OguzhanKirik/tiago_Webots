#include "sensors/depthCameraSensor.h"

#include <iostream>
#include <webots/robot.h>

DepthCameraSensor::DepthCameraSensor() : depthTag(0), isInitialized(false) {}

bool DepthCameraSensor::init(const std::string &name, int timeStep) {
  deviceName = name;
  depthTag = wb_robot_get_device(deviceName.c_str());
  if (!depthTag) {
    isInitialized = false;
    std::cout << "[DEPTH] Device not found: " << deviceName << std::endl;
    return false;
  }

  wb_range_finder_enable(depthTag, timeStep);
  isInitialized = true;
  logStatus();
  return true;
}

const float *DepthCameraSensor::getRangeImage() const {
  if (!isInitialized)
    return nullptr;
  return wb_range_finder_get_range_image(depthTag);
}

int DepthCameraSensor::getWidth() const {
  if (!isInitialized)
    return 0;
  return wb_range_finder_get_width(depthTag);
}

int DepthCameraSensor::getHeight() const {
  if (!isInitialized)
    return 0;
  return wb_range_finder_get_height(depthTag);
}

void DepthCameraSensor::logStatus() const {
  if (!isInitialized) {
    std::cout << "[DEPTH] Not initialized" << std::endl;
    return;
  }

  std::cout << "[DEPTH] Initialized: '" << deviceName << "' "
            << getWidth() << "x" << getHeight() << std::endl;
}
