#include "armor_detection_pkg/libraries/network_detector.hpp"
#include <rclcpp/rclcpp.hpp>

namespace armor_detection_pkg {

NetworkDetector::NetworkDetector() = default;

bool NetworkDetector::initialize(const std::string& config_path) {
    try {
        auto logger = std::make_unique<YoloVino::YoloVinoLogger>(config_path);
        logger->set_info_level(YoloVino::LoggerInfoLevel::debug_info);
        yolo_detector_ = std::make_unique<YoloVino::Yolov5fourpointVino>(std::move(logger));
        return true;
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("network_detector"),
                     "网络检测器初始化失败: %s", e.what());
        return false;
    }
}

std::vector<DetectionResult> NetworkDetector::detect(const cv::Mat& image) {
    std::vector<DetectionResult> results;
    if (!yolo_detector_) {
        RCLCPP_WARN(rclcpp::get_logger("network_detector"), "检测器未初始化");
        return results;
    }
    if (image.empty()) {
        RCLCPP_WARN(rclcpp::get_logger("network_detector"), "输入图像为空");
        return results;
    }

    auto yolo_results = yolo_detector_->safe_predict(image, cv::Rect(0, 0, image.cols, image.rows));
    for (const auto& yolo_result : yolo_results) {
        DetectionResult res;
        res.detected   = true;
        res.class_id   = yolo_result.class_id;
        res.confidence = yolo_result.confidence;
        res.bounding_box = yolo_result.rect;
        for (const auto& kp : yolo_result.keypoints)
            res.corners.emplace_back(kp.x, kp.y);
        results.push_back(res);
    }
    results_ = results;          
    return results;
}

std::vector<cv::Point2f> NetworkDetector::getCorners(int index) {
    if (index < 0 || static_cast<size_t>(index) >= results_.size())
        return {};
    return results_[index].corners;
}

}  // namespace armor_detection_pkg