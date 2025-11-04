#include "armor_detection_pkg/libraries/coordinate_transformer.hpp"
#include <opencv2/calib3d.hpp>
#include <stdexcept>

namespace armor_detection_pkg {

CoordinateTransformer::CoordinateTransformer() {
    // 构造函数实现
}

void CoordinateTransformer::initCameraParams(const cv::Mat& camera_matrix, const cv::Mat& dist_coeffs) {
    camera_matrix_ = camera_matrix.clone();
    dist_coeffs_ = dist_coeffs.clone();
}

Eigen::Vector3d CoordinateTransformer::pixelTo3D(const cv::Point2f& center, const std::vector<cv::Point2f>& corners) {
    if (corners.size() != 4) {
        throw std::runtime_error("Invalid number of corners!");
    }

    cv::Mat rvec, tvec;
    if (!solvePnP(corners, rvec, tvec)) {
        throw std::runtime_error("PnP solving failed!");
    }

    cv::Mat rotation_matrix;
    cv::Rodrigues(rvec, rotation_matrix);
    
    cv::Mat camera_matrix_inv = camera_matrix_.inv();
    cv::Mat point_2d = (cv::Mat_<double>(3,1) << center.x, center.y, 1);
    
    cv::Mat point_3d = rotation_matrix.inv() * (camera_matrix_inv * point_2d - tvec);

    return Eigen::Vector3d(point_3d.at<double>(0), point_3d.at<double>(1), point_3d.at<double>(2));
}

bool CoordinateTransformer::solvePnP(const std::vector<cv::Point2f>& corners_2d, cv::Mat& rvec, cv::Mat& tvec) {
    std::vector<cv::Point3f> armor_points_3d = getArmorPoints3d();
    
    return cv::solvePnP(armor_points_3d, corners_2d, camera_matrix_, dist_coeffs_, rvec, tvec, false, cv::SOLVEPNP_IPPE);
}

std::vector<cv::Point3f> CoordinateTransformer::getArmorPoints3d() const {
    float half_width = 0.135f / 2.0f;  
    float half_height = 0.055f / 2.0f; 

    return {
        cv::Point3f(-half_width, -half_height, 0.0f),  
        cv::Point3f(half_width, -half_height, 0.0f),   
        cv::Point3f(half_width, half_height, 0.0f),    
        cv::Point3f(-half_width, half_height, 0.0f)    
    };
}

} // namespace armor_detection_pkg