#pragma once

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <memory>

namespace armor_detection_pkg {

class CoordinateTransformer {
public:
    CoordinateTransformer();
    ~CoordinateTransformer() = default;

    void initCameraParams(const cv::Mat& camera_matrix, const cv::Mat& dist_coeffs);
    Eigen::Vector3d pixelTo3D(const cv::Point2f& center, const std::vector<cv::Point2f>& corners);

private:
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_;
    bool solvePnP(const std::vector<cv::Point2f>& corners_2d, cv::Mat& rvec, cv::Mat& tvec);
    std::vector<cv::Point3f> getArmorPoints3d() const;
};

} // namespace armor_detection_pkg