#ifndef IMUSENSOR_H
#define IMUSENSOR_H

#include <string>
#include <webots/accelerometer.h>
#include <webots/gyro.h>
#include <webots/inertial_unit.h>

class ImuSensor {
 private:
  WbDeviceTag inertialUnitTag;
  WbDeviceTag gyroTag;
  WbDeviceTag accelerometerTag;
  bool isInitialized;
  std::string inertialUnitName;
  std::string gyroName;
  std::string accelerometerName;

 public:
  ImuSensor();
  ~ImuSensor() = default;

  bool init(const std::string &inertialUnitDeviceName, const std::string &gyroDeviceName,
            const std::string &accelerometerDeviceName, int timeStep);
  bool isReady() const { return isInitialized; }

  const double *getRollPitchYaw() const;
  const double *getQuaternion() const;
  const double *getAngularVelocity() const;
  const double *getLinearAcceleration() const;
  double getRoll() const;
  void logStatus() const;
};

#endif
