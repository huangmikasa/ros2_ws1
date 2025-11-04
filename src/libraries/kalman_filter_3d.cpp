#include "armor_detection_pkg/libraries/kalman_filter_3d.hpp"
#include <iostream>
#include <cmath>

namespace armor_detection_pkg {

KalmanFilter3D::KalmanFilter3D(int state_dim, int measurement_dim)
    : state_dim_(state_dim), measurement_dim_(measurement_dim),
      dt_(0.1), running_time_(0.0), initialized_(false),
      adaptive_filtering_(true), min_confidence_(0.3) {

    // 初始化矩阵尺寸
    state_ = Eigen::VectorXd::Zero(state_dim_);
    covariance_ = Eigen::MatrixXd::Zero(state_dim_, state_dim_);
    F_ = Eigen::MatrixXd::Zero(state_dim_, state_dim_);
    H_ = Eigen::MatrixXd::Zero(measurement_dim_, state_dim_);
    Q_ = Eigen::MatrixXd::Zero(state_dim_, state_dim_);
    R_ = Eigen::MatrixXd::Zero(measurement_dim_, measurement_dim_);
    I_ = Eigen::MatrixXd::Identity(state_dim_, state_dim_);
    R_base_ = Eigen::MatrixXd::Zero(measurement_dim_, measurement_dim_);

    initDefaultParameters();
}

void KalmanFilter3D::initDefaultParameters() {
    // 默认状态转移矩阵 (恒定速度模型)
    F_ = Eigen::MatrixXd::Identity(state_dim_, state_dim_);
    for (int i = 0; i < 3; ++i) {
        F_(i, i + 3) = dt_;  // 位置 = 位置 + 速度 * dt
    }

    // 默认观测矩阵 (只观测位置)
    H_.setZero();
    for (int i = 0; i < measurement_dim_; ++i) {
        H_(i, i) = 1.0;
    }
    // 默认过程噪声协方差
    Q_.setZero();

    base_process_noise_ = 1000.0; // 基础过程噪声强度
    
    // 默认观测噪声协方差
    R_base_.setIdentity();
    R_base_ *= 0.1;  // 位置观测噪声（基础值）
    R_ = R_base_;

    // 默认初始协方差
    covariance_.setIdentity();
    covariance_ *= 0.1;
}

void KalmanFilter3D::init(const Eigen::VectorXd& initial_state,
                         const Eigen::MatrixXd& initial_covariance) {
    if (initial_state.size() != state_dim_) {
        std::cerr << "Error: Initial state dimension mismatch!" << std::endl;
        return;
    }

    state_ = initial_state;
    covariance_ = initial_covariance;
    running_time_ = 0.0;
    initialized_ = true;

    std::cout << "Kalman Filter initialized with state: "
              << state_.transpose() << std::endl;
}

void KalmanFilter3D::predict(double dt) {
    if (!initialized_) {
        std::cerr << "Warning: Kalman filter not initialized!" << std::endl;
        return;
    }

    // 使用传入的时间步长或默认值
    double actual_dt = (dt > 0.0) ? dt : dt_;

    // 更新状态转移矩阵中的时间项（F 依赖 dt）
    for (int i = 0; i < 3; ++i) {
        F_(i, i + 3) = actual_dt;
    }
  
  
    double q_acc = base_process_noise_; // 基础加速度噪声强度
    Eigen::MatrixXd Q_new = Eigen::MatrixXd::Zero(state_dim_, state_dim_);

    // 对于每个轴 (x,y,z) ，设置 2x2 块 (pos, vel)
    for (int axis = 0; axis < 3; ++axis) {
        int i_pos = axis;
        int i_vel = axis + 3;
        double dt2 = actual_dt * actual_dt;
        double dt3 = dt2 * actual_dt;
        double dt4 = dt3 * actual_dt;

        double q11 = q_acc * dt4 / 4.0;  // pos-pos
        double q12 = q_acc * dt3 / 2.0;  // pos-vel
        double q22 = q_acc * dt2;        // vel-vel

        Q_new(i_pos, i_pos) = q11;
        Q_new(i_pos, i_vel) = q12;
        Q_new(i_vel, i_pos) = q12;
        Q_new(i_vel, i_vel) = q22;
    }
    Q_ = Q_new;

    // 预测步骤
    state_ = F_ * state_;
    covariance_ = F_ * covariance_ * F_.transpose() + Q_;

    running_time_ += actual_dt;
}
void KalmanFilter3D::update(const Eigen::VectorXd& measurement, double confidence)
{
    if (!initialized_) {
        std::cerr << "Warning: Kalman filter not initialized!" << std::endl;
        return;
    }
    if (measurement.size() != measurement_dim_) {
        std::cerr << "Error: Measurement dimension mismatch! expect "
                  << measurement_dim_ << ", got " << measurement.size() << std::endl;
        return;
    }
   
    if (adaptive_filtering_) adjustMeasurementNoise(confidence);
    Eigen::MatrixXd S = H_ * covariance_ * H_.transpose() + R_;
    Eigen::MatrixXd K = covariance_ * H_.transpose() * S.inverse();
    Eigen::VectorXd y = measurement - H_ * state_;
    state_ = state_ + K * y;
    Eigen::MatrixXd I_KH = I_ - K * H_;
    covariance_ = I_KH * covariance_ * I_KH.transpose() + K * R_ * K.transpose();
}
void KalmanFilter3D::adjustMeasurementNoise(double confidence) {
    if (confidence < min_confidence_) {
        confidence = min_confidence_;
    }

    // 根据置信度调整观测噪声
    // 置信度越低，观测噪声越大
    double noise_scale = 1.0 / std::max(confidence, 0.01);
    R_ = R_base_ * noise_scale;
}

void KalmanFilter3D::reset() {
    state_.setZero();
    covariance_.setIdentity();
    covariance_ *= 0.1;
    running_time_ = 0.0;
    initialized_ = false;
    R_ = R_base_;  
}

void KalmanFilter3D::setAdaptiveFiltering(bool enable, double min_confidence) {
    adaptive_filtering_ = enable;
    min_confidence_ = min_confidence;
}

} // namespace armor_detection_pkg
