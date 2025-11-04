#include "detect_msg_interface.hpp"
#include <rclcpp/rclcpp.hpp>

namespace detect_msg_interface {

detect_msg::msg::NNDetectData toROSMsg(const YoloVino::NNDetectData& yolo_data) {
    detect_msg::msg::NNDetectData msg;
    
    // 基本检测信息
    msg.class_id = yolo_data.class_id;
    msg.confidence = yolo_data.confidence;
    
    // 边界框信息
    msg.x = yolo_data.rect.x;
    msg.y = yolo_data.rect.y;
    msg.width = yolo_data.rect.width;
    msg.height = yolo_data.rect.height;
    
    // 关键点信息
    msg.keypoints.reserve(yolo_data.keypoints.size());
    for (const auto& kpt : yolo_data.keypoints) {
        geometry_msgs::msg::Point point;
        point.x = kpt.x;
        point.y = kpt.y;
        point.z = kpt.z;  // 置信度存储在z坐标
        msg.keypoints.push_back(point);
    }
    
    return msg;
}

detect_msg::msg::NNDetectArray toROSMsgArray(
    const std::vector<DetectionResult>& detection_results,
    const sensor_msgs::msg::Image& image) {
    
    detect_msg::msg::NNDetectArray msg;
    msg.header = image.header;  // 使用图像的时间戳
    msg.image = image;
    
    for (const auto& result : detection_results) {
        msg.detections.push_back(toROSMsg(result));
    }
    
    return msg;
}

} // namespace detect_msg_interface
