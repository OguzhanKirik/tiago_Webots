#ifndef TIAGOSENSORS_H
#define TIAGOSENSORS_H

#include <vector>
#include <string>
#include <webots/lidar.h>
#include <webots/accelerometer.h>
#include <webots/gyro.h>
#include <webots/inertial_unit.h>
#include <webots/touch_sensor.h>
#include <webots/robot.h>
#include <webots/range_finder.h>
#include <webots/camera.h>

class tiagoSensors{
    public:
    tiagoSensors() =default;
    ~tiagoSensors() = default;
    
    //bool init(const std::string &name, int timeStep);
    //bool init(std::vector<WbDeviceTag> tags, const std::vector<std::string>& names, int timeStep);
    bool isready()  const {return isInitialized;}
    LidarSensor lidar;
    ImuSensor imu;
    BaseTouchSensor touch;
    RgbCameraSensor camera;
    DepthCameraSensor depthCamera;
    RangeFinderSensor rangeFinder;
    JointPositionSensor jointPosition;

    
    private:
    bool isInitialized;

};
#endif // TIAGOSENSORS_H