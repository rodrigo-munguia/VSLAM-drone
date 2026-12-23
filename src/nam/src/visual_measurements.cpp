#include "visual_measurements.hpp"

#include "camera_distortion.hpp"

#include <cmath>

namespace nam
{
namespace
{

ProjectionStatus map_distortion_status(DistortionStatus s, bool depth_issue)
{
  switch (s) {
    case DistortionStatus::Ok:
      return ProjectionStatus::ValidInsideImage;  // caller may override inside/outside
    case DistortionStatus::OutsideValidDomain:
      return ProjectionStatus::OutsideValidDomain;
    case DistortionStatus::InvalidCalibration:
      return ProjectionStatus::InvalidCameraModel;
    case DistortionStatus::InvalidInput:
      return depth_issue ? ProjectionStatus::InvalidDepth : ProjectionStatus::InvalidInput;
    default:
      return ProjectionStatus::InvalidInput;
  }
}

}  // namespace

bool compute_camera_pose(
  const NavigationState & nav,
  const CameraModelConfig & model,
  CameraPose & pose_out)
{
  if (!validate_camera_model(model) || !nav.has_exact_nav_dimension() || !nav.is_finite()) {
    return false;
  }
  arma::mat::fixed<3, 3> R_WA;
  if (!rotation_matrix_WB(nav.quaternion(), R_WA)) {
    return false;
  }
  arma::mat::fixed<3, 3> R_AC;
  if (!camera_to_ahrs_rotation(model.extrinsics, R_AC)) {
    return false;
  }
  pose_out.R_WC = R_WA * R_AC;
  pose_out.p_WC = nav.position_world() + R_WA * model.extrinsics.p_AC;
  return true;
}

bool world_point_to_camera(
  const NavigationState & nav,
  const arma::vec::fixed<3> & m_W,
  const CameraModelConfig & model,
  arma::vec::fixed<3> & m_C_out)
{
  if (!validate_camera_model(model) || !nav.has_exact_nav_dimension() || !nav.is_finite() ||
      !is_finite_vec(m_W)) {
    return false;
  }
  arma::mat::fixed<3, 3> R_WA;
  if (!rotation_matrix_WB(nav.quaternion(), R_WA)) {
    return false;
  }
  arma::mat::fixed<3, 3> R_AC;
  if (!camera_to_ahrs_rotation(model.extrinsics, R_AC)) {
    return false;
  }
  const arma::vec::fixed<3> d_W = m_W - nav.position_world();
  const arma::vec::fixed<3> y_A = R_WA.t() * d_W;
  m_C_out = R_AC.t() * (y_A - model.extrinsics.p_AC);
  return true;
}

bool project_camera_point(
  const arma::vec::fixed<3> & m_C,
  const CameraIntrinsics & K,
  double min_depth_m,
  LandmarkProjection & result)
{
  result = LandmarkProjection{};
  if (!is_finite_vec(m_C) || !(min_depth_m > 0.0) || !std::isfinite(min_depth_m) ||
      !(K.fx > 0.0) || !(K.fy > 0.0) || K.width <= 0 || K.height <= 0) {
    result.status = ProjectionStatus::InvalidInput;
    return false;
  }
  if (!supported_distortion_coeffs(K)) {
    result.status = ProjectionStatus::InvalidCameraModel;
    return false;
  }
  const double Z = m_C(2);
  if (!(Z > min_depth_m) || !std::isfinite(Z)) {
    result.status = ProjectionStatus::InvalidDepth;
    result.m_C = m_C;
    return false;
  }

  RadialDomain domain = compute_radial_domain(radial_from_intrinsics(K));
  CameraProjectionJacResult proj;
  if (!project_distorted_with_jacobian(m_C, K, min_depth_m, domain, proj, false)) {
    result.m_C = m_C;
    result.status = map_distortion_status(proj.status, true);
    if (proj.status == DistortionStatus::InvalidInput && !(Z > min_depth_m)) {
      result.status = ProjectionStatus::InvalidDepth;
    }
    return false;
  }

  result.m_C = m_C;
  result.pixel = proj.pixel;
  const double u = proj.pixel(0);
  const double v = proj.pixel(1);
  const bool inside =
    (u >= 0.0) && (u <= static_cast<double>(K.width - 1)) &&
    (v >= 0.0) && (v <= static_cast<double>(K.height - 1));
  result.status = inside ? ProjectionStatus::ValidInsideImage
                         : ProjectionStatus::ValidOutsideImage;
  return true;
}

bool project_landmark(
  const NavigationState & nav,
  const arma::vec::fixed<3> & m_W,
  const CameraModelConfig & model,
  LandmarkProjection & result)
{
  result = LandmarkProjection{};
  if (!validate_camera_model(model)) {
    result.status = ProjectionStatus::InvalidCameraModel;
    return false;
  }
  arma::vec::fixed<3> m_C;
  if (!world_point_to_camera(nav, m_W, model, m_C)) {
    result.status = ProjectionStatus::InvalidInput;
    return false;
  }
  // Prefer cached radial domain from finalize_camera_model when present.
  if (model.radial_domain.valid) {
    result = LandmarkProjection{};
    if (!is_finite_vec(m_C) || !(model.min_depth_m > 0.0)) {
      result.status = ProjectionStatus::InvalidInput;
      return false;
    }
    const double Z = m_C(2);
    if (!(Z > model.min_depth_m) || !std::isfinite(Z)) {
      result.m_C = m_C;
      result.status = ProjectionStatus::InvalidDepth;
      return false;
    }
    CameraProjectionJacResult proj;
    if (!project_distorted_with_jacobian(
          m_C, model.intrinsics, model.min_depth_m, model.radial_domain, proj, false)) {
      result.m_C = m_C;
      result.status = map_distortion_status(proj.status, true);
      return false;
    }
    result.m_C = m_C;
    result.pixel = proj.pixel;
    const auto & K = model.intrinsics;
    const bool inside =
      (proj.pixel(0) >= 0.0) && (proj.pixel(0) <= static_cast<double>(K.width - 1)) &&
      (proj.pixel(1) >= 0.0) && (proj.pixel(1) <= static_cast<double>(K.height - 1));
    result.status = inside ? ProjectionStatus::ValidInsideImage
                           : ProjectionStatus::ValidOutsideImage;
    return true;
  }
  return project_camera_point(m_C, model.intrinsics, model.min_depth_m, result);
}

}  // namespace nam
