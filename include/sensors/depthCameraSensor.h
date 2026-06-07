#ifndef DEPTHCAMERASENSOR_H
#define DEPTHCAMERASENSOR_H

#include <string>
#include <webots/range_finder.h>

class DepthCameraSensor {
 private:
  WbDeviceTag depthTag;
  bool isInitialized;
  std::string deviceName;

 public:
  DepthCameraSensor();
  ~DepthCameraSensor() = default;

  bool init(const std::string &name, int timeStep);
  bool isReady() const { return isInitialized; }

  const float *getRangeImage() const;
  int getWidth() const;
  int getHeight() const;
  void logStatus() const;
};

#endif
