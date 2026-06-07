#ifndef SONARARRAYSENSOR_H
#define SONARARRAYSENSOR_H

#include <array>
#include <string>
#include <webots/distance_sensor.h>

class SonarArraySensor {
 private:
  static constexpr int kSensorCount = 3;
  std::array<WbDeviceTag, kSensorCount> sonarTags;
  std::array<std::string, kSensorCount> sonarNames;
  bool isInitialized;

 public:
  SonarArraySensor();
  ~SonarArraySensor() = default;

  bool init(const std::array<std::string, kSensorCount> &deviceNames, int timeStep);
  bool isReady() const { return isInitialized; }

  std::array<double, kSensorCount> getValues() const;
  double getMinValue() const;
  bool hasObstacleWithin(double threshold) const;
  void logStatus() const;
};

#endif
