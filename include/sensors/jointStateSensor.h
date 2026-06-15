#ifndef JOINTSTATESENSOR_H
#define JOINTSTATESENSOR_H

#include <array>
#include <string>
#include <webots/position_sensor.h>

class JointStateSensor {
 public:
  static constexpr int kJointSensorCount = 14;
  static constexpr int kRightWheelJointIndex = 12;
  static constexpr int kLeftWheelJointIndex = 13;
  static const std::array<std::string, kJointSensorCount> kDefaultSensorNames;
  
 private:
  std::array<WbDeviceTag, kJointSensorCount> sensorTags;
  std::array<std::string, kJointSensorCount> sensorNames;
  bool isInitialized;

 public:
  JointStateSensor();
  ~JointStateSensor() = default;

  bool init(const std::array<std::string, kJointSensorCount> &deviceNames, int timeStep);
  bool isReady() const { return isInitialized; }

  std::array<double, kJointSensorCount> getValues() const;
  double getValue(int index) const;
  void logStatus() const;
};

#endif
