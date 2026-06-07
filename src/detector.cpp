#include "detector.h"

#include <algorithm>
#include <cmath>
#include <opencv2/opencv.hpp>

Detector::Detector()
  : rgbCamera(nullptr), depthCamera(nullptr), detectionThreshold(1.5f), minObstaclePixels(100) {
  std::cout << "Detector created (default constructor)" << std::endl;
}

Detector::Detector(const RgbCameraSensor *rgb, const DepthCameraSensor *depth, float threshold)
  : rgbCamera(rgb), depthCamera(depth), detectionThreshold(threshold), minObstaclePixels(100) {
  std::cout << "Detector initialized with sensor wrappers" << std::endl;
  std::cout << "Detection threshold: " << threshold << " meters" << std::endl;
}

void Detector::setSensors(const RgbCameraSensor *rgb, const DepthCameraSensor *depth) {
  rgbCamera = rgb;
  depthCamera = depth;
  std::cout << "Sensor wrappers configured" << std::endl;
}

void Detector::setDetectionThreshold(float threshold) {
  detectionThreshold = threshold;
  std::cout << "Detection threshold updated to: " << threshold << " meters" << std::endl;
}

SensorFrame Detector::getCurrentFrame() {
  SensorFrame frame;
  
  if (rgbCamera && depthCamera && rgbCamera->isReady() && depthCamera->isReady()) {
    frame.rgb = rgbCamera->getImage();
    frame.depth = depthCamera->getRangeImage();
    frame.width = rgbCamera->getWidth();
    frame.height = rgbCamera->getHeight();
  } else {
    frame.rgb = nullptr;
    frame.depth = nullptr;
    frame.width = 0;
    frame.height = 0;
  }
  
  return frame;
}

std::vector<ObstacleInfo> Detector::analyzeDepthData(const SensorFrame& frame) {
  std::vector<ObstacleInfo> obstacles;
  
  if (!frame.depth || frame.width == 0 || frame.height == 0) {
    return obstacles;
  }
  
  // Grid-based obstacle detection
  const int gridSize = 20;  // pixels per grid cell
  const int gridWidth = frame.width / gridSize;
  const int gridHeight = frame.height / gridSize;
  
  std::vector<std::vector<bool>> obstacleGrid(gridHeight, std::vector<bool>(gridWidth, false));
  std::vector<std::vector<float>> minDepthGrid(gridHeight, std::vector<float>(gridWidth, INFINITY));
  
  // Analyze depth data in grid cells
  for (int y = 0; y < frame.height; ++y) {
    for (int x = 0; x < frame.width; ++x) {
      float depth = frame.depth[y * frame.width + x];
      
      // Check if obstacle is within threshold
      if (depth < detectionThreshold && depth > 0.1f) {  // 0.1m min to filter noise
        int gridX = x / gridSize;
        int gridY = y / gridSize;
        
        if (gridX < gridWidth && gridY < gridHeight) {
          obstacleGrid[gridY][gridX] = true;
          minDepthGrid[gridY][gridX] = std::min(minDepthGrid[gridY][gridX], depth);
        }
      }
    }
  }
  
  // Find connected obstacle regions
  std::vector<std::vector<bool>> visited(gridHeight, std::vector<bool>(gridWidth, false));
  
  for (int gy = 0; gy < gridHeight; ++gy) {
    for (int gx = 0; gx < gridWidth; ++gx) {
      if (obstacleGrid[gy][gx] && !visited[gy][gx]) {
        // Flood fill to find obstacle region
        ObstacleInfo obstacle;
        int minX = gx, maxX = gx, minY = gy, maxY = gy;
        float totalDepth = 0.0f;
        int pixelCount = 0;
        
        std::vector<std::pair<int, int>> stack;
        stack.push_back({gx, gy});
        
        while (!stack.empty()) {
          auto [cx, cy] = stack.back();
          stack.pop_back();
          
          if (cx < 0 || cx >= gridWidth || cy < 0 || cy >= gridHeight)
            continue;
          if (visited[cy][cx] || !obstacleGrid[cy][cx])
            continue;
          
          visited[cy][cx] = true;
          minX = std::min(minX, cx);
          maxX = std::max(maxX, cx);
          minY = std::min(minY, cy);
          maxY = std::max(maxY, cy);
          totalDepth += minDepthGrid[cy][cx];
          pixelCount++;
          
          // Add neighbors
          stack.push_back({cx + 1, cy});
          stack.push_back({cx - 1, cy});
          stack.push_back({cx, cy + 1});
          stack.push_back({cx, cy - 1});
        }
        
        // Create obstacle info if significant
        if (pixelCount > 2) {  // At least 2 grid cells
          obstacle.centerX = ((minX + maxX) / 2) * gridSize + gridSize / 2;
          obstacle.centerY = ((minY + maxY) / 2) * gridSize + gridSize / 2;
          obstacle.width = (maxX - minX + 1) * gridSize;
          obstacle.height = (maxY - minY + 1) * gridSize;
          obstacle.distance = totalDepth / pixelCount;
          obstacles.push_back(obstacle);
        }
      }
    }
  }
  
  return obstacles;
}

void Detector::visualizeDetections(const std::vector<ObstacleInfo>& obstacles) {
  if (obstacles.empty()) {
    std::cout << "[DETECTOR] No obstacles detected" << std::endl;
  } else {
    std::cout << "\n[DETECTOR] Found " << obstacles.size() << " obstacle(s):" << std::endl;
    for (size_t i = 0; i < obstacles.size(); ++i) {
      std::cout << "  Obstacle #" << (i + 1) << ":" << std::endl;
      std::cout << "    Distance: " << obstacles[i].distance << " m" << std::endl;
      std::cout << "    Position: (" << obstacles[i].centerX << ", " 
                << obstacles[i].centerY << ")" << std::endl;
      std::cout << "    Size: " << obstacles[i].width << "x" 
                << obstacles[i].height << " px" << std::endl;
      
      // Warning for close obstacles
      if (obstacles[i].distance < 0.5f) {
        std::cout << "    *** WARNING: VERY CLOSE OBSTACLE! ***" << std::endl;
      } else if (obstacles[i].distance < 1.0f) {
        std::cout << "    ** CAUTION: Close obstacle **" << std::endl;
      }
    }
    std::cout << std::endl;
  }
}

void Detector::detectObstacles() {
  if (!rgbCamera || !depthCamera || !rgbCamera->isReady() || !depthCamera->isReady()) {
    std::cout << "[DETECTOR] Warning: Sensor wrappers not initialized" << std::endl;
    return;
  }
  
  // Get current sensor frame
  SensorFrame frame = getCurrentFrame();
  
  if (!frame.depth || !frame.rgb) {
    std::cout << "[DETECTOR] Warning: No camera data available" << std::endl;
    return;
  }
  
  // Analyze depth data for obstacles
  std::vector<ObstacleInfo> obstacles = analyzeDepthData(frame);
  
  // Visualize detections
  visualizeDetections(obstacles);
}

// ========== OpenCV Integration Methods ==========

cv::Mat Detector::convertRGBToMat(const SensorFrame& frame) {
  if (!frame.rgb || frame.width == 0 || frame.height == 0) {
    return cv::Mat();
  }
  
  // Webots camera returns BGRA format
  cv::Mat image(frame.height, frame.width, CV_8UC4, (void*)frame.rgb);
  cv::Mat rgb;
  cv::cvtColor(image, rgb, cv::COLOR_BGRA2BGR);
  
  return rgb;
}

cv::Mat Detector::convertDepthToMat(const SensorFrame& frame) {
  if (!frame.depth || frame.width == 0 || frame.height == 0) {
    return cv::Mat();
  }
  
  // Create Mat from depth data (float array)
  cv::Mat depthMat(frame.height, frame.width, CV_32FC1, (void*)frame.depth);
  
  // Normalize for visualization (0-5 meters to 0-255)
  cv::Mat depthVisualization;
  depthMat.convertTo(depthVisualization, CV_8UC1, 255.0 / 5.0);
  
  return depthVisualization;
}

std::vector<cv::Rect> Detector::detectColoredObjects(const cv::Scalar& lowerBound, const cv::Scalar& upperBound) {
  SensorFrame frame = getCurrentFrame();
  cv::Mat rgb = convertRGBToMat(frame);
  
  std::vector<cv::Rect> detections;
  
  if (rgb.empty()) {
    return detections;
  }
  
  // Convert to HSV for better color detection
  cv::Mat hsv;
  cv::cvtColor(rgb, hsv, cv::COLOR_BGR2HSV);
  
  // Create mask with color range
  cv::Mat mask;
  cv::inRange(hsv, lowerBound, upperBound, mask);
  
  // Morphological operations to reduce noise
  cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5));
  cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
  
  // Find contours
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  
  // Get bounding boxes for significant contours
  for (const auto& contour : contours) {
    double area = cv::contourArea(contour);
    if (area > 500) {  // Minimum area threshold
      cv::Rect bbox = cv::boundingRect(contour);
      detections.push_back(bbox);
      std::cout << "[OPENCV] Colored object detected at (" << bbox.x << ", " 
                << bbox.y << ") size: " << bbox.width << "x" << bbox.height << std::endl;
    }
  }
  
  return detections;
}

void Detector::visualizeDepth() {
  SensorFrame frame = getCurrentFrame();
  cv::Mat depthVis = convertDepthToMat(frame);
  
  if (depthVis.empty()) {
    std::cout << "[OPENCV] No depth data to visualize" << std::endl;
    return;
  }
  
  // Apply colormap for better visualization
  cv::Mat coloredDepth;
  cv::applyColorMap(depthVis, coloredDepth, cv::COLORMAP_JET);
  
  // Display (note: this requires X11/display support)
  cv::imshow("Depth Visualization", coloredDepth);
  cv::waitKey(1);  // Non-blocking display
}
