#ifndef GRIPPER_H
#define GRIPPER_H

#include <webots/motor.h>
#include <iostream>

class Gripper {
 private:
  WbDeviceTag gripperMotor;
  double openVelocity;
  double closeVelocity;
  bool isInitialized;
  
 public:
  Gripper();
  Gripper(WbDeviceTag motor, double velocity = 0.4);
  ~Gripper();
  
  void init(WbDeviceTag motor, double velocity = 0.4);
  void open();
  void close();
  void stop();
  void setVelocity(double vel);
  bool isReady() const { return isInitialized; }
};

#endif
