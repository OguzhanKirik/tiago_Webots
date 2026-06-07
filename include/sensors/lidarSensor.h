#ifndef LIDARSENSOR_H
#define LIDARSENSOR_H

#include <webots/lidar.h>
#include <string>

class LidarSensor {
 private:
  WbDeviceTag lidarTag;
  bool isInitialized;
  int horizontalResolution;
  int numberOfLayers;
  double minRange;
  double maxRange;
  std::string deviceName;

 public:
  LidarSensor();
  ~LidarSensor();

  bool init(const std::string &name, int timeStep);
  bool init(WbDeviceTag tag, const std::string &name, int timeStep);
  bool isReady() const { return isInitialized; }

  const float *getRangeImage() const;
  int getHorizontalResolution() const;
  int getNumberOfLayers() const;
  double getMinRange() const { return minRange; }
  double getMaxRange() const { return maxRange; }
  float getMinDistance() const;
  bool hasObstacleWithin(float threshold) const;
  void logStatus() const;
};

#endif
