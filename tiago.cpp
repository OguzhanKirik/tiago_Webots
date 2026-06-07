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

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "detector.h"
#include "gripper.h"
#include "sensors/baseTouchSensor.h"
#include "sensors/depthCameraSensor.h"
#include "sensors/imuSensor.h"
#include "sensors/jointStateSensor.h"
#include "sensors/lidarSensor.h"
#include "sensors/rgbCameraSensor.h"
#include "sensors/sonarArraySensor.h"
#include <webots/camera.h>
#include <webots/device.h>
#include <webots/keyboard.h>
#include <webots/motor.h>
#include <webots/nodes.h>
#include <webots/range_finder.h>
#include <webots/robot.h>

#define MAX_SPEED 7.0  // [rad/s]
#define MOTOR_LEFT 10
#define MOTOR_RIGHT 11
#define N_PARTS 12

static WbDeviceTag robot_parts[N_PARTS];
static Gripper* gripper_ptr = nullptr;

static const char *device_type_name(WbNodeType type) {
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

static void log_available_devices() {
  const int device_count = wb_robot_get_number_of_devices();
  printf("Available Webots devices (%d):\n", device_count);
  for (int i = 0; i < device_count; ++i) {
    const WbDeviceTag device = wb_robot_get_device_by_index(i);
    const char *device_name = wb_device_get_name(device);
    const char *device_type = device_type_name(wb_device_get_node_type(device));
    printf("  [%02d] %s (%s)\n", i, device_name ? device_name : "unknown",
           device_type ? device_type : "unknown");
  }
}

static double gripper_velocity_for_robot(const char *robot_name) {
  if (robot_name && strcmp(robot_name, "TIAGo 2F-85") == 0)
    return 0.4;
  if (robot_name && strcmp(robot_name, "TIAGo 2F-140") == 0)
    return 0.3;
  return 0.4;
}

static void check_keyboard() {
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

int main(int /* argc */, char ** /* argv */) {
  // init webots stuff
  wb_robot_init();

  const int time_step = wb_robot_get_basic_time_step();
  const char *robot_name = wb_robot_get_name();
  log_available_devices();

  RgbCameraSensor rgbCamera;
  rgbCamera.init("Astra rgb", time_step);

  DepthCameraSensor depthCamera;
  depthCamera.init("Astra depth", time_step);

  Detector detector(&rgbCamera, &depthCamera, 1.5f);

  ImuSensor imu;
  imu.init("inertial unit", "gyro", "accelerometer", time_step);

  LidarSensor lidar;
  lidar.init("Hokuyo URG-04LX-UG01", time_step);

  SonarArraySensor sonars;
  sonars.init(std::array<std::string, 3>{"base_sonar_01_link", "base_sonar_02_link", "base_sonar_03_link"},
              time_step);

  BaseTouchSensor bumper;
  bumper.init("base_cover_link", time_step);

  JointStateSensor jointStates;
  jointStates.init(std::array<std::string, JointStateSensor::kJointSensorCount>{"torso_lift_joint_sensor",
                    "arm_1_joint_sensor",
                    "arm_2_joint_sensor",
                    "arm_3_joint_sensor",
                    "arm_4_joint_sensor",
                    "arm_5_joint_sensor",
                    "arm_6_joint_sensor",
                    "arm_7_joint_sensor",
                    "front left finger joint sensor",
                    "front right finger sensor",
                    "head_1_joint_sensor",
                    "head_2_joint_sensor",
                    "wheel_right_joint_sensor",
                    "wheel_left_joint_sensor"},
                   time_step);

  // Try to initialize the Robotiq gripper variant used in this world.
  WbDeviceTag gripper_motor = wb_robot_get_device("front::left finger joint");
  Gripper gripper;
  if (gripper_motor) {
    const double gripper_velocity = gripper_velocity_for_robot(robot_name);
    gripper.init(gripper_motor, gripper_velocity);
    gripper_ptr = &gripper;
    printf("Robot: %s\n", robot_name ? robot_name : "unknown");
    printf("Gripper initialized on 'front::left finger joint' with velocity %.2f\n", gripper_velocity);
    printf("Controls: G=open, H=close, J=stop\n");
  } else {
    printf("Robot: %s\n", robot_name ? robot_name : "unknown");
    printf("No Robotiq gripper motor found on this robot variant\n");
    printf("To use gripper, load 'tiago_robotiq_grippers.wbt' world\n");
  }

  // get devices
  // initialize the robot's information
  const char *names[N_PARTS] = {"head_2_joint", "head_1_joint", "torso_lift_joint", "arm_1_joint",
                                "arm_2_joint",  "arm_3_joint",  "arm_4_joint",      "arm_5_joint",
                                "arm_6_joint",  "arm_7_joint",  "wheel_left_joint", "wheel_right_joint"};

  double target_pos[N_PARTS] = {0.24, -0.67, 0.09, 0.07, 0.26, -3.16, 1.27, 1.32, 0.0, 1.41, INFINITY, INFINITY};

  // configures and achieves the robot's position desired
  for (int i = 0; i < N_PARTS; i++) {
    robot_parts[i] = wb_robot_get_device(names[i]);
    wb_motor_set_velocity(robot_parts[i], wb_motor_get_max_velocity(robot_parts[i]) / 2.0);
    wb_motor_set_position(robot_parts[i], target_pos[i]);
  }

  // print user instructions
  printf("You can drive this robot by selecting the 3D window and pressing the keyboard arrows.\n");
  if (gripper_ptr && gripper_ptr->isReady()) {
    printf("Gripper controls: G=open, H=close, J=stop\n");
  }

  // enable keyboard and start forward motion
  wb_keyboard_enable(time_step);

  const double initialTime = wb_robot_get_time();
  int loopCounter = 0;

  while (wb_robot_step(time_step) != -1) {
    check_keyboard();
    detector.detectObstacles();
    if (lidar.isReady() && loopCounter % 30 == 0) {
      const float minDistance = lidar.getMinDistance();
      printf("[LIDAR] Min distance: %.3f m\n", minDistance);
    }
    if (imu.isReady() && loopCounter % 30 == 0) {
      const double *rpy = imu.getRollPitchYaw();
      if (rpy)
        printf("[IMU] RPY: roll=%.3f pitch=%.3f yaw=%.3f\n", rpy[0], rpy[1], rpy[2]);
    }
    if (sonars.isReady() && loopCounter % 30 == 0) {
      const auto sonarValues = sonars.getValues();
      printf("[SONAR] Values: %.3f %.3f %.3f | min=%.3f\n", sonarValues[0], sonarValues[1],
             sonarValues[2], sonars.getMinValue());
    }
    if (jointStates.isReady() && loopCounter % 30 == 0) {
      const auto jointValues = jointStates.getValues();
      printf("[JOINT] torso=%.3f arm1=%.3f head1=%.3f gripperL=%.3f wheelR=%.3f\n",
             jointValues[0], jointValues[1], jointValues[10], jointValues[8], jointValues[12]);
    }
    if (bumper.isReady() && bumper.isPressed() && loopCounter % 30 == 0)
      printf("[TOUCH] Base bumper pressed\n");
    loopCounter++;

    // Hello mouvement
    const double time = wb_robot_get_time() - initialTime;
    wb_motor_set_position(robot_parts[8], 0.3 * sin(5.0 * time) - 0.3);
  };

  wb_robot_cleanup();
  return 0;
}
