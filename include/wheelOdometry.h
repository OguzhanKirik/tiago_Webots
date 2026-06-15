#ifndef WHEEL_ODOMETRY_H
#define WHEEL_ODOMETRY_H

#include <cmath>

class WheelOdometry {
    public:
        WheelOdometry()=default;
        ~WheelOdometry() = default;
        //WheelOdometry(const double& wheelRadius, const double& wheelBase);

        bool init(const double& wheelRadius, const double& wheelBase);
        void reset(const double& leftWheelPos, const double& rightWheelPos);
        bool update(const double& leftWheelPos, const double& rightWheelPos, const double& dt);
        
        double getX() const{return x;};
        double getY() const{return y;};
        double getTheta() const{return theta;};
        double getLinearVelocity() const{return linearVelocity;};
        double getAngularVelocity() const{return angularVelocity;};
        bool isReady() const { return isInitialized; }
        static constexpr double kWheelRadius = 0.0985;
        static constexpr double kWheelBase = 0.4044;

        private:
        double x=0.0;      // Position in meters
        double y=0.0;      // Position in meters
        double theta=0.0;  // Orientation in radians 

        double linearVelocity=0.0;  // Linear velocity in meters per second
        double angularVelocity=0.0; // Angular velocity in radians per second   

        double wheelRadius =0.0;    // Radius of the wheels in meters
        double wheelBase =0.0;      // Distance between the two wheels in meters

        double prevLeftWheelPos=0.0;  // Previous position of the left wheel in meters
        double prevRightWheelPos=0.0; // Previous position of the right wheel in meters
        bool isInitialized=false;          // Flag to check if the odometry has been initialized

    };   
#endif // WHEEL_ODOMETRY_H
