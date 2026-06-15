/*
 * Copyright 1996-2024 Cyberbotics Ltd.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     https://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Description: Simple controller to make an "Hello" mouvement.
 *              It is also possible to move the robot with the keyboard arrows.
 */

#include <array>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string>
#include "detector.h"
#include "gripper.h"
#include "sensors/baseTouchSensor.h"
#include "sensors/depthCameraSensor.h"
#include "sensors/imuSensor.h"
#include "sensors/jointStateSensor.h"
#include "sensors/lidarSensor.h"
#include "sensors/rgbCameraSensor.h"
#include "sensors/sonarArraySensor.h"
#include "sensors/tiagoSensors.h"
#include <webots/camera.h>
#include <webots/device.h>
#include <webots/keyboard.h>
#include <webots/motor.h>
#include <webots/nodes.h>
#include <webots/range_finder.h>
#include <webots/robot.h>

#include "robotState.h"
#include "robotStateEstimator.h"

#define MAX_SPEED 7.0  // [rad/s]
#define MOTOR_LEFT 10
#define MOTOR_RIGHT 11
#define N_PARTS 12
namespace {
WbDeviceTag robot_parts[N_PARTS];
Gripper* gripper_ptr = nullptr;

enum class EstimatorMode {
  WheelOdometry,
  Ekf,
  Ukf
};
constexpr EstimatorMode kEstimatorMode = EstimatorMode::Ukf;

constexpr std::array<const char *, N_PARTS> kPartNames = {
    "head_2_joint", "head_1_joint", "torso_lift_joint", "arm_1_joint",
    "arm_2_joint", "arm_3_joint", "arm_4_joint", "arm_5_joint",
    "arm_6_joint", "arm_7_joint", "wheel_left_joint", "wheel_right_joint"};

constexpr std::array<double, N_PARTS> kTargetPositions = {
    0.24, -0.67, 0.09, 0.07, 0.26, -3.16, 1.27, 1.32, 0.0, 1.41, INFINITY, INFINITY};

const std::string device_type_name(WbNodeType type) {
  switch (type) {
    case WB_NODE_ACCELEROMETER: return "Accelerometer";
    case WB_NODE_CAMERA: return "Camera";
    case WB_NODE_COMPASS: return "Compass";
    case WB_NODE_DISTANCE_SENSOR: return "DistanceSensor";
    case WB_NODE_GPS: return "GPS";
    case WB_NODE_GYRO: return "Gyro";
    case WB_NODE_INERTIAL_UNIT: return "InertialUnit";
    case WB_NODE_LIDAR: return "Lidar";
    case WB_NODE_LIGHT_SENSOR: return "LightSensor";
    case WB_NODE_LINEAR_MOTOR: return "LinearMotor";
    case WB_NODE_POSITION_SENSOR: return "PositionSensor";
    case WB_NODE_RADAR: return "Radar";
    case WB_NODE_RANGE_FINDER: return "RangeFinder";
    case WB_NODE_ROTATIONAL_MOTOR: return "RotationalMotor";
    case WB_NODE_TOUCH_SENSOR: return "TouchSensor";
    default: return "Other";
  }
}

void log_available_devices() {
  const int device_count = wb_robot_get_number_of_devices();
  printf("Available Webots devices (%d):\n", device_count);
  for (int i = 0; i < device_count; ++i) {
    const WbDeviceTag device = wb_robot_get_device_by_index(i);
    const char *device_name = wb_device_get_name(device);
    const std::string device_type = device_type_name(wb_device_get_node_type(device));
    printf("  [%02d] %s (%s)\n", i, device_name ? device_name : "unknown",
           !device_type.empty() ? device_type.c_str() : "unknown");
  }
}

double gripper_velocity_for_robot(const std::string& robot_name) {
  if (robot_name == "TIAGo 2F-85")
    return 0.4;
  if (robot_name == "TIAGo 2F-140")
    return 0.3;
  return 0.4;
}

Gripper init_gripper(const std::string& robot_name) {
  WbDeviceTag gripper_motor = wb_robot_get_device("front::left finger joint");
  Gripper gripper;

  printf("Robot: %s\n", robot_name.c_str());

  if (!gripper_motor) {
    printf("No Robotiq gripper motor found on this robot variant\n");
    printf("To use gripper, load 'tiago_robotiq_grippers.wbt' world\n");
    return gripper;
  }

  const double gripper_velocity = gripper_velocity_for_robot(robot_name);
  gripper.init(gripper_motor, gripper_velocity);
  printf("Gripper initialized on 'front::left finger joint' with velocity %.2f\n", gripper_velocity);
  printf("Controls: G=open, H=close, J=stop\n");
  return gripper;
}

void check_keyboard() {
  double speeds_left = 0.0, speeds_right = 0.0;

  int key = wb_keyboard_get_key();
  if (key >= 0) {
    switch (key) {
      case WB_KEYBOARD_UP:
        speeds_left = MAX_SPEED;
        speeds_right = MAX_SPEED;
        break;
      case WB_KEYBOARD_DOWN:
        speeds_left = -MAX_SPEED;
        speeds_right = -MAX_SPEED;
        break;
      case WB_KEYBOARD_RIGHT:
        speeds_left = MAX_SPEED;
        speeds_right = -MAX_SPEED;
        break;
      case WB_KEYBOARD_LEFT:
        speeds_left = -MAX_SPEED;
        speeds_right = MAX_SPEED;
        break;
      case 'G':  // Open gripper
        if (gripper_ptr && gripper_ptr->isReady()) {
          gripper_ptr->open();
        }
        break;
      case 'H':  // Close gripper
        if (gripper_ptr && gripper_ptr->isReady()) {
          gripper_ptr->close();
        }
        break;
      case 'J':  // Stop gripper
        if (gripper_ptr && gripper_ptr->isReady()) {
          gripper_ptr->stop();
        }
        break;
    }
  }

  wb_motor_set_velocity(robot_parts[MOTOR_LEFT], speeds_left);
  wb_motor_set_velocity(robot_parts[MOTOR_RIGHT], speeds_right);
}
}  // namespace

int main(int /* argc */, char ** /* argv */) {
  // init webots stuff
  wb_robot_init();

  const int time_step = wb_robot_get_basic_time_step();
  const std::string robot_name = wb_robot_get_name();
  log_available_devices();

  TiagoSensors sensors;
  sensors.init(time_step);

  //Detector detector(&sensors.rgb, &sensors.depth, 1.5f);

  Gripper gripper = init_gripper(robot_name);
  if (gripper.isReady()) {
    gripper_ptr = &gripper;
  }


  // configures and achieves the robot's position desired
  for (int i = 0; i < N_PARTS; i++) {
    robot_parts[i] = wb_robot_get_device(kPartNames[i]);
    wb_motor_set_velocity(robot_parts[i], wb_motor_get_max_velocity(robot_parts[i]) / 2.0);
    wb_motor_set_position(robot_parts[i], kTargetPositions[i]);
  }

  // print user instructions
  printf("You can drive this robot by selecting the 3D window and pressing the keyboard arrows.\n");
  if (gripper_ptr && gripper_ptr->isReady()) {
    printf("Gripper controls: G=open, H=close, J=stop\n");
  }

  // enable keyboard and start forward motion
  wb_keyboard_enable(time_step);

  RobotState robotState;
  RobotStateEstimator robotStateEstimator;
  robotStateEstimator.init(time_step);

  // Step once so position sensors are sampled before resetting odometry.
  // Without this, wb_position_sensor_get_value returns NaN, poisoning all
  // subsequent odometry calculations.
  wb_robot_step(time_step);
  if (robotStateEstimator.isReady()) {
    robotStateEstimator.resetFromSensors();
  }

  const double initialTime = wb_robot_get_time();
  double previousTime = initialTime;
  int loopCounter = 0;

  while (wb_robot_step(time_step) != -1) {
    check_keyboard();

    const double currentTime = wb_robot_get_time();
    const double dt = currentTime - previousTime;
    previousTime = currentTime;

    if (sensors.imu.isReady()) {
      const double *rpy = sensors.imu.getRollPitchYaw();
      const double *angularVelocity = sensors.imu.getAngularVelocity();
      const double *linearAcceleration = sensors.imu.getLinearAcceleration();

      if (rpy) {
        robotState.imu.roll = rpy[0];
        robotState.imu.pitch = rpy[1];
        robotState.imu.yaw = rpy[2];
      }

      if (angularVelocity) {
        robotState.imu.angularVelocityX = angularVelocity[0];
        robotState.imu.angularVelocityY = angularVelocity[1];
        robotState.imu.angularVelocityZ = angularVelocity[2];
      }

      if (linearAcceleration) {
        robotState.imu.linearAccelerationX = linearAcceleration[0];
        robotState.imu.linearAccelerationY = linearAcceleration[1];
        robotState.imu.linearAccelerationZ = linearAcceleration[2];
      }
    }

    bool estimatorUpdated = false;
    if (robotStateEstimator.isReady()) {
      if (kEstimatorMode == EstimatorMode::WheelOdometry) {
        estimatorUpdated = robotStateEstimator.update(robotState, currentTime);
      } else if (kEstimatorMode == EstimatorMode::Ekf) {
        estimatorUpdated = robotStateEstimator.update(robotState, currentTime) &&
                           robotStateEstimator.updateWithEkf(robotState, dt);
      } else if (kEstimatorMode == EstimatorMode::Ukf) {
        robotState.timestamp = currentTime;
        estimatorUpdated = robotStateEstimator.updateWithUkf(robotState, dt);
      }
    }

    if (estimatorUpdated && loopCounter % 30 == 0) {
      const auto &jointValues = robotState.joints.positions;
      printf("[JOINT] torso=%.3f arm1=%.3f head1=%.3f gripperL=%.3f wheelR=%.3f\n",
             jointValues[0], jointValues[1], jointValues[10], jointValues[8],
             jointValues[JointStateSensor::kRightWheelJointIndex]);

      if (kEstimatorMode == EstimatorMode::WheelOdometry) {
        printf("[ODOMETRY] x=%.3f m, y=%.3f m, theta=%.3f rad\n",
               robotState.pose.x, robotState.pose.y, robotState.pose.theta);
      } else if (kEstimatorMode == EstimatorMode::Ekf) {
        printf("[EKF] x=%.3f m, y=%.3f m, theta=%.3f rad\n",
               robotState.pose.x, robotState.pose.y, robotState.pose.theta);
      } else if (kEstimatorMode == EstimatorMode::Ukf) {
        printf("[UKF] x=%.3f m, y=%.3f m, theta=%.3f rad\n",
               robotState.pose.x, robotState.pose.y, robotState.pose.theta);
      }
    }

    //detector.detectObstacles();
    // if (sensors.lidar.isReady() && loopCounter % 30 == 0) {
    //   const float minDistance = sensors.lidar.getMinDistance();
    //   printf("[LIDAR] Min distance: %.3f m\n", minDistance);
    // }
    // if (sensors.imu.isReady() && loopCounter % 30 == 0) {
    //   printf("[IMU] RPY: roll=%.3f pitch=%.3f yaw=%.3f\n", robotState.imu.roll, robotState.imu.pitch,
    //          robotState.imu.yaw);
    // }
    // if (sensors.sonars.isReady() && loopCounter % 30 == 0) {
    //   const auto sonarValues = sensors.sonars.getValues();
    //   printf("[SONAR] Values: %.3f %.3f %.3f | min=%.3f\n", sonarValues[0], sonarValues[1],
    //          sonarValues[2], sensors.sonars.getMinValue());
    // }
    // if (sensors.bumper.isReady() && sensors.bumper.isPressed() && loopCounter % 30 == 0)
    //   printf("[TOUCH] Base bumper pressed\n");
    loopCounter++;

    // Hello mouvement
    const double time = currentTime - initialTime;
    wb_motor_set_position(robot_parts[8], 0.3 * sin(5.0 * time) - 0.3);
  }

  wb_robot_cleanup();
  return 0;
}
