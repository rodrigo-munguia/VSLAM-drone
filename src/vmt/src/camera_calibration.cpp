#include "camera_calibration.hpp"

#include <cmath>

namespace vmt
{
namespace
{

bool is_finite_matx33(const cv::Matx33d & M)
{
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      if (!std::isfinite(M(r, c))) {
        return false;
      }
    }
  }
  return true;
}

bool accepted_pinhole_coeff_count(std::size_t n)
{
  return n == 0 || n == 4 || n == 5 || n == 8 || n == 12 || n == 14;
}

}  // namespace

bool validate_camera_calibration(
  const CameraCalibration & calib,
  std::string * error_message)
{
  auto fail = [&](const char * msg) {
    if (error_message != nullptr) {
      *error_message = msg;
    }
    return false;
  };

  if (calib.distortion_model == DistortionModel::Fisheye ||
    calib.distortion_model == DistortionModel::Equidistant)
  {
    return fail(
      "unsupported distortion model (fisheye/equidistant not accepted)");
  }

  if (calib.distortion_model != DistortionModel::None &&
    calib.distortion_model != DistortionModel::PinholeRadTan)
  {
    return fail("unknown distortion model");
  }

  if (!is_finite_matx33(calib.K)) {
    return fail("nonfinite camera intrinsics");
  }

  const double fx = calib.K(0, 0);
  const double fy = calib.K(1, 1);
  if (!(fx > 0.0) || !(fy > 0.0)) {
    return fail("nonpositive focal length");
  }

  // Light structural check: last row should be [0,0,1] for a pinhole K.
  if (std::abs(calib.K(2, 0)) > 1e-9 || std::abs(calib.K(2, 1)) > 1e-9 ||
    std::abs(calib.K(2, 2) - 1.0) > 1e-6)
  {
    return fail("intrinsic matrix is not a conventional pinhole K");
  }

  if (calib.distortion_model == DistortionModel::None) {
    for (double c : calib.dist_coeffs) {
      if (!std::isfinite(c)) {
        return fail("nonfinite distortion coefficients");
      }
      if (std::abs(c) > 0.0) {
        return fail("DistortionModel::None requires zero distortion coefficients");
      }
    }
  } else {
    if (!accepted_pinhole_coeff_count(calib.dist_coeffs.size())) {
      return fail(
        "incompatible pinhole distortion coefficient count "
        "(accepted: 0, 4, 5, 8, 12, 14)");
    }
    for (double c : calib.dist_coeffs) {
      if (!std::isfinite(c)) {
        return fail("nonfinite distortion coefficients");
      }
    }
  }

  if (calib.image_width < 0 || calib.image_height < 0) {
    return fail("negative image dimensions");
  }
  if (calib.image_width > 0 && calib.image_height > 0) {
    const double cx = calib.K(0, 2);
    const double cy = calib.K(1, 2);
    if (!std::isfinite(cx) || !std::isfinite(cy)) {
      return fail("nonfinite principal point");
    }
  }

  if (error_message != nullptr) {
    error_message->clear();
  }
  return true;
}

cv::Mat distortion_coeffs_mat(const CameraCalibration & calib)
{
  if (calib.dist_coeffs.empty()) {
    return cv::Mat();
  }
  cv::Mat d(static_cast<int>(calib.dist_coeffs.size()), 1, CV_64F);
  for (std::size_t i = 0; i < calib.dist_coeffs.size(); ++i) {
    d.at<double>(static_cast<int>(i), 0) = calib.dist_coeffs[i];
  }
  return d;
}

}  // namespace vmt
