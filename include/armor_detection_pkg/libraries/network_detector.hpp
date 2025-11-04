#pragma once
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>
#include "yolo_vino.hpp"

namespace armor_detection_pkg {

struct DetectionResult {
    bool detected = false;
    int class_id = -1;
    float confidence = 0.0f;
    cv::Rect bounding_box;
    std::vector<cv::Point2f> corners;
};

class NetworkDetector {
public:
    NetworkDetector();
    bool initialize(const std::string& config_path);
    std::vector<DetectionResult> detect(const cv::Mat& image);
    std::vector<cv::Point2f> getCorners(int index);

private:
    std::unique_ptr<YoloVino::Yolov5fourpointVino> yolo_detector_;
    std::vector<DetectionResult> results_;
};

} // namespace armor_detection_pkg