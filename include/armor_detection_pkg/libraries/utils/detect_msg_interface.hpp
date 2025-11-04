#pragma once
#include "detect_msg/msg/n_n_detect_data.hpp"
#include "detect_msg/msg/n_n_detect_array.hpp"
#include "yolo_vino.hpp"
#include "network_detector.hpp"
#include <sensor_msgs/msg/image.hpp>
#include <opencv2/opencv.hpp>

namespace detect_msg_interface {

// 将YoloVino结果转换为ROS2消息
detect_msg::msg::NNDetectData toROSMsg(const YoloVino::NNDetectData& yolo_data);

// 将NetworkDetector结果转换为ROS2消息  
detect_msg::msg::NNDetectData toROSMsg(const DetectionResult& detection_result);

// 创建检测数组消息（带图像）
detect_msg::msg::NNDetectArray toROSMsgArray(
    const std::vector<YoloVino::NNDetectData>& yolo_results,
    const sensor_msgs::msg::Image& image);

detect_msg::msg::NNDetectArray toROSMsgArray(
    const std::vector<DetectionResult>& detection_results,
    const sensor_msgs::msg::Image& image);

// 从ROS2消息转换回内部格式
YoloVino::NNDetectData fromROSMsg(const detect_msg::msg::NNDetectData& ros_msg);
DetectionResult fromROSMsgToDetectionResult(const detect_msg::msg::NNDetectData& ros_msg);

// 工具函数
geometry_msgs::msg::Point toPointMsg(float x, float y, float z = 0.0);
cv::Rect fromROSMsgToRect(const detect_msg::msg::NNDetectData& ros_msg);
std::vector<cv::Point3f> fromROSMsgToKeypoints(const detect_msg::msg::NNDetectData& ros_msg);

} // namespace detect_msg_interface