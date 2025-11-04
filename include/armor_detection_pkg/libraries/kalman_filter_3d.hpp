#pragma once
#include <Eigen/Dense>
namespace armor_detection_pkg {
class KalmanFilter3D {
public:
    //初始化维度
    KalmanFilter3D(int state_dim = 6, int measurement_dim = 3);
    //初始u化状态和置信度
    void init(const Eigen::VectorXd& initial_state, const Eigen::MatrixXd& initial_covariance);
    //预测下一状态
    void predict(double dt);
    //更新状态
    void update(const Eigen::VectorXd& measurement, double confidence);
    //重置状态
    void reset();
    //自适应滤波设置
    void setAdaptiveFiltering(bool enable, double min_confidence);
    //判断是否初始化然后获取状态
    bool isInitialized() const { return initialized_; }
    Eigen::VectorXd getState() const { return state_; }
    Eigen::Vector3d getPosition() const { return state_.head(3); }
    Eigen::Vector3d getVelocity() const { return state_.tail(3); }
private:
    void initDefaultParameters();
    void adjustMeasurementNoise(double confidence);
    int state_dim_;
    int measurement_dim_;
    double dt_;
    double running_time_;
    bool initialized_;
    bool adaptive_filtering_;
    double min_confidence_;

    double base_process_noise_;  // === ADDED === 基础过程噪声强度（用于动态构建Q）

    
    Eigen::VectorXd state_;//状态向量
    Eigen::MatrixXd covariance_;//协方差矩阵
    Eigen::MatrixXd F_;//状态转移矩阵
    Eigen::MatrixXd H_;//观测矩阵
    Eigen::MatrixXd Q_;//过程噪声协方差
    Eigen::MatrixXd R_;//观测噪声协方差
    Eigen::MatrixXd I_;//单位矩阵
    Eigen::MatrixXd R_base_;//基础观测噪声协方差
};
}