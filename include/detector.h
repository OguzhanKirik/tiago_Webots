#ifndef DETECTOR_H
#define DETECTOR_H

#include "sensors/depthCameraSensor.h"
#include "sensors/rgbCameraSensor.h"
#include "sensor.h"
#include <opencv2/opencv.hpp>
#include <iostream>
#include <vector>

struct ObstacleInfo {
  float distance;
  int centerX;
  int centerY;
  int width;
  int height;
};

class Detector {
 private:
  const RgbCameraSensor *rgbCamera;
  const DepthCameraSensor *depthCamera;
  float detectionThreshold;  // meters
  int minObstaclePixels;
  
  SensorFrame getCurrentFrame();
  std::vector<ObstacleInfo> analyzeDepthData(const SensorFrame& frame);
  void visualizeDetections(const std::vector<ObstacleInfo>& obstacles);
  
  // OpenCV helper methods
  cv::Mat convertRGBToMat(const SensorFrame& frame);
  cv::Mat convertDepthToMat(const SensorFrame& frame);
  
 public:
  Detector();
  Detector(const RgbCameraSensor *rgb, const DepthCameraSensor *depth, float threshold = 1.5f);
  ~Detector() = default;

  void detectObstacles();
  void setDetectionThreshold(float threshold);
  void setSensors(const RgbCameraSensor *rgb, const DepthCameraSensor *depth);
  
  // OpenCV-based detection methods
  std::vector<cv::Rect> detectColoredObjects(const cv::Scalar& lowerBound, const cv::Scalar& upperBound);
  void visualizeDepth();
};

#endif
