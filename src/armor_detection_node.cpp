#include "rclcpp/rclcpp.hpp"
#include "detect_msg/msg/nn_detect_array.hpp"
#include "armor_detection_pkg/libraries/kalman_filter_3d.hpp"

#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.hpp>  // ROS2 与 OpenCV 图像转换
#include <sensor_msgs/image_encodings.hpp>  // 图像编码格式支持
#include <Eigen/Dense>  // 线性代数库

using namespace Eigen;
using namespace armor_detection_pkg;

class ArmorDetectionNode : public rclcpp::Node {
public:
    ArmorDetectionNode() : Node("armor_detection_node") {
        RCLCPP_INFO(this->get_logger(), "ArmorDetectionNode started");

        // 订阅 detect 结果 
        sub_ = this->create_subscription<detect_msg::msg::NNDetectArray>(
            "/detect_results", 10,
            std::bind(&ArmorDetectionNode::detectCallback, this, std::placeholders::_1));

        // 初始化 3D 卡尔曼滤波器 
        kalman_ = std::make_unique<KalmanFilter3D>(6, 3);
        VectorXd x0(6);
        x0.setZero();
        MatrixXd P0 = MatrixXd::Identity(6, 6) * 10.0;
        kalman_->init(x0, P0);
        kalman_->setAdaptiveFiltering(true, 0.3);

        // CHANGED: 不再用 this->now() 作为 last time 的基准（用消息头时间）
        first_msg_received_ = false;

        missing_count_ = 0;
        missing_threshold_ = 30;  // 允许短暂遮挡（约1秒）
    }

private:
    rclcpp::Subscription<detect_msg::msg::NNDetectArray>::SharedPtr sub_;
    std::unique_ptr<KalmanFilter3D> kalman_;

    cv_bridge::CvImagePtr last_image_;  // 存储上一次图像（防卡顿）
    int missing_count_;
    int missing_threshold_;

    // CHANGED: 用来存上一次消息的时间戳（来自消息 header）
    rclcpp::Time last_msg_time_;
    bool first_msg_received_;

    void detectCallback(const detect_msg::msg::NNDetectArray::SharedPtr msg) {
        bool has_detection = false;
        Vector3d obs_center(0, 0, 0);
        double conf = 0.0;

        // CHANGED: 计算当前消息时间（优先 image.header.stamp，再 msg->header.stamp，再退回 this->now()）
        rclcpp::Time curr_msg_time;
        bool got_msg_time = false;

        if (msg) {
            // 如果消息内包含 image 并且 image.header 有时间戳，优先使用（sensor 采样时间）
            if (!msg->image.data.empty() && msg->image.header.stamp.sec != 0) {
                curr_msg_time = rclcpp::Time(msg->image.header.stamp);
                got_msg_time = true;
            }
            // 否则尝试使用消息本身的 header.stamp（若 detect_msg 定义了 header）
            else if (msg->header.stamp.sec != 0) {
                curr_msg_time = rclcpp::Time(msg->header.stamp);
                got_msg_time = true;
            }
        }

        if (!got_msg_time) {
            // 退回到节点时间 —— 并记录警告（仅在开发/调试时）
            curr_msg_time = this->now();
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "detect_msg has no valid header stamp; using node time as fallback.");
        }

        // CHANGED: 计算 dt 基于消息时间戳
        double dt = 1.0 / 30.0; // default fallback
        if (!first_msg_received_) {
            // 首次接收，不计算间隔，记录时间
            last_msg_time_ = curr_msg_time;
            first_msg_received_ = true;
            dt = 1.0 / 30.0; // first frame fallback
        } else {
            dt = (curr_msg_time - last_msg_time_).seconds();
            // 防止 dt 非法（负值或极大跳变），做裁剪
            if (dt <= 0.0 || dt > 0.5) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                     "Unusual dt=%f from message stamps, clamping to 1/30.", dt);
                dt = 1.0 / 30.0;
            }
            last_msg_time_ = curr_msg_time;
        }

        // 判断是否有有效检测 
        if (msg && !msg->detections.empty()) {
            const auto &det = msg->detections[0];
            if (det.keypoints.size() >= 4) {
                for (int i = 0; i < 4; ++i) {
                    obs_center.x() += det.keypoints[i].x;
                    obs_center.y() += det.keypoints[i].y;
                }
                obs_center /= 4.0;
                conf = det.confidence;
                has_detection = true;
                missing_count_ = 0;
            }
        }

        // KF 预测 
        kalman_->predict(dt);  
        VectorXd prior_state = kalman_->getState();
        Vector3d prior_center = prior_state.head<3>();

        Vector3d post_center = prior_center;  // 默认 = 先验
        if (has_detection) {
            // 有观测 -> 更新 
            VectorXd z(3);
            z << obs_center.x(), obs_center.y(), 0.0;
            kalman_->update(z, conf);
            VectorXd posterior = kalman_->getState();
            post_center = posterior.head<3>();
        } else {
            // 没观测 -> 仅预测 
            missing_count_++;
        }

        // 图像处理
        cv::Mat img;
        if (msg && !msg->image.data.empty()) {
            // 有新图像则更新 last_image_
            try {
                last_image_ = cv_bridge::toCvCopy(msg->image, msg->image.encoding);
                img = last_image_->image.clone();
            } catch (cv_bridge::Exception &e) {
                RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
                return;
            }
        } else if (last_image_) {
            // 没有新图像，用上一帧继续绘制（防卡顿）
            img = last_image_->image.clone();
        } else {
            return;  // 首帧没图像直接跳过
        }

        // 绘制结果 
        // 红色：先验中心点（预测）
        cv::circle(img, cv::Point2f(prior_center.x(), prior_center.y()), 5, cv::Scalar(0, 0, 255), -1);
        // 蓝色：后验中心点（更新后）
        cv::circle(img, cv::Point2f(post_center.x(), post_center.y()), 5, cv::Scalar(255, 0, 0), -1);

        // 绿色：观测值（来自检测的实际中心）
        if (has_detection) {
            cv::circle(img, cv::Point2f(obs_center.x(), obs_center.y()), 4, cv::Scalar(0, 255, 0), -1);
        }

        cv::putText(img, "Red=Predict  Blue=Update  Green=Obs", cv::Point(20, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2);

        if (!has_detection) {
            cv::putText(img, "NO DETECTION (Predict Only)", cv::Point(20, 60),
                        cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
        }

        if (missing_count_ > missing_threshold_) {
            cv::putText(img, "TARGET LOST", cv::Point(20, 90),
                        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 255), 2);
        }

        cv::imshow("KF Center Tracking", img);
        cv::waitKey(1);
    }
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ArmorDetectionNode>());
    rclcpp::shutdown();
    return 0;
}
