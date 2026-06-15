#include "wheelOdometry.h"


bool WheelOdometry::init(const double& wheelRadius, const double& wheelBase){
    if(wheelRadius <= 0 || wheelBase <= 0){
        return false; // Invalid parameters
    }
    this->wheelRadius = wheelRadius;
    this->wheelBase = wheelBase;
    this->isInitialized = true;
    return true;
}


void WheelOdometry::reset(const double& leftWheelPos, const double& rightWheelPos) {
  x = 0.0;
  y = 0.0;
  theta = 0.0;
  linearVelocity = 0.0;
  angularVelocity = 0.0;
  prevLeftWheelPos = leftWheelPos;
  prevRightWheelPos = rightWheelPos;
  isInitialized = true;
}


bool WheelOdometry::update(const double& leftWheelPos, const double& rightWheelPos, const double& dt){
    if(!isInitialized || dt <= 0.0){
        return false;
    }

    double leftDistance = (leftWheelPos - prevLeftWheelPos) * wheelRadius;
    double rightDistance = (rightWheelPos - prevRightWheelPos) * wheelRadius;

    double deltaDistance = (leftDistance + rightDistance) / 2.0;
    double deltaTheta = (rightDistance - leftDistance) / wheelBase;

    x += deltaDistance * cos(theta + deltaTheta / 2.0);
    y += deltaDistance * sin(theta + deltaTheta / 2.0);
    theta += deltaTheta;

    linearVelocity = deltaDistance / dt;
    angularVelocity = deltaTheta / dt;

    prevLeftWheelPos = leftWheelPos;
    prevRightWheelPos = rightWheelPos;

    return true;
}
