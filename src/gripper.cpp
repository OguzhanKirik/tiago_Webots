#include "gripper.h"

Gripper::Gripper() 
  : gripperMotor(0), openVelocity(0.4), closeVelocity(-0.4), isInitialized(false) {
  std::cout << "[GRIPPER] Created (not initialized)" << std::endl;
}

Gripper::Gripper(WbDeviceTag motor, double velocity)
  : gripperMotor(motor), openVelocity(velocity), closeVelocity(-velocity), isInitialized(false) {
  if (motor) {
    // Set to velocity control mode
    wb_motor_set_position(motor, INFINITY);
    isInitialized = true;
    std::cout << "[GRIPPER] Initialized with velocity: " << velocity << std::endl;
  }
}

Gripper::~Gripper() {
  std::cout << "[GRIPPER] Destroyed" << std::endl;
}

void Gripper::init(WbDeviceTag motor, double velocity) {
  gripperMotor = motor;
  openVelocity = velocity;
  closeVelocity = -velocity;
  
  if (motor) {
    // Set to velocity control mode
    wb_motor_set_position(motor, INFINITY);
    isInitialized = true;
    std::cout << "[GRIPPER] Initialized with velocity: " << velocity << std::endl;
  }
}

void Gripper::open() {
  if (!isInitialized) {
    std::cout << "[GRIPPER] Error: Not initialized!" << std::endl;
    return;
  }
  wb_motor_set_velocity(gripperMotor, openVelocity);
  std::cout << "[GRIPPER] Opening..." << std::endl;
}

void Gripper::close() {
  if (!isInitialized) {
    std::cout << "[GRIPPER] Error: Not initialized!" << std::endl;
    return;
  }
  wb_motor_set_velocity(gripperMotor, closeVelocity);
  std::cout << "[GRIPPER] Closing..." << std::endl;
}

void Gripper::stop() {
  if (!isInitialized) {
    std::cout << "[GRIPPER] Error: Not initialized!" << std::endl;
    return;
  }
  wb_motor_set_velocity(gripperMotor, 0.0);
  std::cout << "[GRIPPER] Stopped" << std::endl;
}

void Gripper::setVelocity(double vel) {
  openVelocity = vel;
  closeVelocity = -vel;
  std::cout << "[GRIPPER] Velocity updated to: " << vel << std::endl;
}
