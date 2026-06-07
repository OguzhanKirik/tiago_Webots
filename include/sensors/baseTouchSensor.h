#ifndef BASETOUCHSENSOR_H
#define BASETOUCHSENSOR_H

#include <string>
#include <webots/touch_sensor.h>

class BaseTouchSensor {
 private:
  WbDeviceTag touchTag;
  bool isInitialized;
  std::string deviceName;

 public:
  BaseTouchSensor();
  ~BaseTouchSensor() = default;

  bool init(const std::string &name, int timeStep);
  bool isReady() const { return isInitialized; }

  double getValue() const;
  bool isPressed() const;
  void logStatus() const;
};

#endif
