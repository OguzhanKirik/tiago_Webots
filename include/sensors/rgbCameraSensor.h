#ifndef RGBCAMERASENSOR_H
#define RGBCAMERASENSOR_H

#include <string>
#include <webots/camera.h>

class RgbCameraSensor {
 private:
  WbDeviceTag cameraTag;
  bool isInitialized;
  std::string deviceName;

 public:
  RgbCameraSensor();
  ~RgbCameraSensor() = default;

  bool init(const std::string &name, int timeStep);
  bool isReady() const { return isInitialized; }

  const unsigned char *getImage() const;
  int getWidth() const;
  int getHeight() const;
  void logStatus() const;
};

#endif
