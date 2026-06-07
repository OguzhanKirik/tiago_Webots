#include "sensors/rgbCameraSensor.h"

#include <iostream>
#include <webots/robot.h>

RgbCameraSensor::RgbCameraSensor() : cameraTag(0), isInitialized(false) {}

bool RgbCameraSensor::init(const std::string &name, int timeStep) {
  deviceName = name;
  cameraTag = wb_robot_get_device(deviceName.c_str());
  if (!cameraTag) {
    isInitialized = false;
    std::cout << "[RGB] Device not found: " << deviceName << std::endl;
    return false;
  }

  wb_camera_enable(cameraTag, timeStep);
  isInitialized = true;
  logStatus();
  return true;
}

const unsigned char *RgbCameraSensor::getImage() const {
  if (!isInitialized)
    return nullptr;
  return wb_camera_get_image(cameraTag);
}

int RgbCameraSensor::getWidth() const {
  if (!isInitialized)
    return 0;
  return wb_camera_get_width(cameraTag);
}

int RgbCameraSensor::getHeight() const {
  if (!isInitialized)
    return 0;
  return wb_camera_get_height(cameraTag);
}

void RgbCameraSensor::logStatus() const {
  if (!isInitialized) {
    std::cout << "[RGB] Not initialized" << std::endl;
    return;
  }

  std::cout << "[RGB] Initialized: '" << deviceName << "' "
            << getWidth() << "x" << getHeight() << std::endl;
}
