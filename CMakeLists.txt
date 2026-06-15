cmake_minimum_required(VERSION 3.10)
project(tiago_robotiq_grippers_controller)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find OpenCV
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# Find Eigen3
find_path(EIGEN3_INCLUDE_DIR Eigen/Dense
    PATHS
        /opt/homebrew/include/eigen3
        /usr/local/include/eigen3
        /usr/include/eigen3
)

if(NOT EIGEN3_INCLUDE_DIR)
    message(FATAL_ERROR "Eigen3 not found. Install Eigen or set EIGEN3_INCLUDE_DIR.")
endif()

# Find Webots installation
if(APPLE)
    set(WEBOTS_HOME "/Applications/Webots.app/Contents" CACHE PATH "Path to Webots installation")
elseif(UNIX)
    set(WEBOTS_HOME "/usr/local/webots" CACHE PATH "Path to Webots installation")
elseif(WIN32)
    set(WEBOTS_HOME "C:/Program Files/Webots" CACHE PATH "Path to Webots installation")
endif()

# Include directories
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/sensors
    ${CMAKE_CURRENT_SOURCE_DIR}/include/filters
    ${EIGEN3_INCLUDE_DIR}
    ${WEBOTS_HOME}/include/controller/c
    ${WEBOTS_HOME}/include/controller/cpp
)

# Link directories
link_directories(
    ${WEBOTS_HOME}/lib/controller
)

# Source files
set(SOURCES
    tiago.cpp
    src/sensors/baseTouchSensor.cpp
    src/sensors/depthCameraSensor.cpp
    src/detector.cpp
    src/gripper.cpp
    src/robotStateEstimator.cpp
    src/sensors/imuSensor.cpp
    src/sensors/jointStateSensor.cpp
    src/sensors/lidarSensor.cpp
    src/sensors/rgbCameraSensor.cpp
    src/sensors/sonarArraySensor.cpp
    src/wheelOdometry.cpp
    src/filters/robotUKFState.cpp
)

set(CONTROLLER_TARGET tiago_robotiq_grippers_cpp)

# Create executable
add_executable(${CONTROLLER_TARGET} ${SOURCES})

# Link Webots libraries
if(APPLE)
    target_link_libraries(${CONTROLLER_TARGET}
        ${WEBOTS_HOME}/lib/controller/libController.dylib
        ${WEBOTS_HOME}/lib/controller/libCppController.dylib
        ${OpenCV_LIBS}
    )
elseif(UNIX)
    target_link_libraries(${CONTROLLER_TARGET}
        Controller
        CppController
        ${OpenCV_LIBS}
    )
elseif(WIN32)
    target_link_libraries(${CONTROLLER_TARGET}
        Controller
        CppController
        ${OpenCV_LIBS}
    )
endif()

# Webots resolves native controllers by looking for an executable that matches
# the controller directory name in the controller root.
set_target_properties(${CONTROLLER_TARGET} PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
)
