#include "camera_model.hpp"

#include "camera_distortion.hpp"

#include <cmath>

namespace nam
{
namespace
{

constexpr double kDefaultFovRad = 1.57;
constexpr int kDefaultWidth = 400;
constexpr int kDefaultHeight = 240;

}  // namespace

bool finalize_camera_model(CameraModelConfig & model, double conditioning_margin)
{
  model.radial_domain = compute_radial_domain(
    radial_from_intrinsics(model.intrinsics), conditioning_margin);
  return model.radial_domain.valid;
}

bool camera_model_covers_full_image(const CameraModelConfig & model)
{
  if (!model.radial_domain.valid || model.intrinsics.width <= 0 ||
      model.intrinsics.height <= 0 || !(model.intrinsics.fx > 0.0) ||
      !(model.intrinsics.fy > 0.0)) {
    return false;
  }
  const auto & K = model.intrinsics;
  const double us[2] = {0.0, static_cast<double>(K.width - 1)};
  const double vs[2] = {0.0, static_cast<double>(K.height - 1)};
  double max_rd = 0.0;
  for (double u : us) {
    for (double v : vs) {
      const double xd = (u - K.cx) / K.fx;
      const double yd = (v - K.cy) / K.fy;
      max_rd = std::max(max_rd, std::hypot(xd, yd));
    }
  }
  return max_rd <= model.radial_domain.max_distorted_r * (1.0 + 1e-12);
}

bool validate_camera_model(const CameraModelConfig & model)
{
  const auto & K = model.intrinsics;
  if (K.width <= 0 || K.height <= 0) {
    return false;
  }
  if (!(K.fx > 0.0) || !(K.fy > 0.0) || !std::isfinite(K.fx) || !std::isfinite(K.fy)) {
    return false;
  }
  if (!std::isfinite(K.cx) || !std::isfinite(K.cy)) {
    return false;
  }
  if (!supported_distortion_coeffs(K)) {
    return false;
  }
  RadialDomain domain = model.radial_domain;
  if (!domain.valid) {
    domain = compute_radial_domain(radial_from_intrinsics(K));
  }
  if (!domain.valid) {
    return false;
  }
  if (!is_finite_vec(model.extrinsics.p_AC)) {
    return false;
  }
  arma::vec::fixed<4> qn;
  if (!quat_normalize(model.extrinsics.q_AC, qn)) {
    return false;
  }
  if (!(model.min_depth_m > 0.0) || !std::isfinite(model.min_depth_m)) {
    return false;
  }
  return true;
}

CameraModelConfig make_default_slam_payload_camera_model()
{
  CameraModelConfig model;
  model.intrinsics.width = kDefaultWidth;
  model.intrinsics.height = kDefaultHeight;
  // Match payload_ros.calibration / webots-pinhole-default.json (pixel-center).
  model.intrinsics.fx =
    static_cast<double>(kDefaultWidth) / (2.0 * std::tan(kDefaultFovRad / 2.0));
  model.intrinsics.fy = model.intrinsics.fx;
  model.intrinsics.cx = 0.5 * static_cast<double>(kDefaultWidth - 1);
  model.intrinsics.cy = 0.5 * static_cast<double>(kDefaultHeight - 1);
  model.intrinsics.distortion_k.zeros();

  // slam-default.json: camera position_m [0.1,0,0], quaternion_xyzw [√2/2, −√2/2, 0, 0]
  model.extrinsics.p_AC = arma::vec::fixed<3>({0.1, 0.0, 0.0});
  arma::vec::fixed<4> q;
  const double a = std::sqrt(0.5);
  (void)quaternion_from_ros_xyzw(a, -a, 0.0, 0.0, q);
  model.extrinsics.q_AC = q;
  model.min_depth_m = 0.1;
  model.observation_domain = CameraImageDomain::Raw;
  model.optical_frame = "payload_camera_optical";
  (void)finalize_camera_model(model);
  return model;
}

bool camera_to_ahrs_rotation(
  const CameraExtrinsics & ext,
  arma::mat::fixed<3, 3> & R_AC)
{
  return rotation_matrix_WB(ext.q_AC, R_AC);
}

}  // namespace nam
