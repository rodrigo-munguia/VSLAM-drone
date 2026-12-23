#ifndef VMT_CAMERA_CALIBRATION_HPP
#define VMT_CAMERA_CALIBRATION_HPP

// Minimal ROS-independent camera calibration for geometric localization
// (VMT-IMPL-A3a). Conventional OpenCV pinhole family only — fisheye /
// equidistant models are rejected explicitly and must not be reinterpreted.

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace vmt
{

enum class DistortionModel
{
  // Zero distortion (empty or all-zero coefficients).
  None = 0,
  // OpenCV pinhole radial/tangential (+ optional rational / thin-prism / tilted).
  // Accepted coefficient counts: 0, 4, 5, 8, 12, 14.
  PinholeRadTan = 1,
  // Explicitly unsupported — validation fails; never treated as pinhole.
  Fisheye = 2,
  Equidistant = 3,
};

struct CameraCalibration
{
  // Intrinsic matrix (double). Rows: [fx, 0, cx; 0, fy, cy; 0, 0, 1].
  cv::Matx33d K = cv::Matx33d::eye();

  // Distortion coefficients in OpenCV order for the selected model.
  std::vector<double> dist_coeffs;

  DistortionModel distortion_model = DistortionModel::PinholeRadTan;

  // Optional image size for light validation (0 = unused).
  int image_width = 0;
  int image_height = 0;
};

// Returns true if calibration is usable for PnP / projectPoints.
bool validate_camera_calibration(
  const CameraCalibration & calib,
  std::string * error_message = nullptr);

// Distortion vector as CV_64F column Mat for OpenCV APIs (may be empty).
cv::Mat distortion_coeffs_mat(const CameraCalibration & calib);

}  // namespace vmt

#endif  // VMT_CAMERA_CALIBRATION_HPP
