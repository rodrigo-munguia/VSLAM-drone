#include "visual_jacobians.hpp"

#include "camera_distortion.hpp"
#include "quaternion_math.hpp"

#include <cmath>
#include <limits>

namespace nam
{
namespace
{

// ∂y/∂q_hat for y = R(q_hat)^T d with unit q_hat = [s,r], using the
// polynomial extension:
//   y = (s² - r·r) d + 2 r (r·d) - 2 s (r × d)
bool rotated_vector_unit_jacobian(
  const arma::vec::fixed<4> & q_hat,
  const arma::vec::fixed<3> & d,
  arma::mat::fixed<3, 4> & J_unit)
{
  const double s = q_hat(0);
  const arma::vec::fixed<3> r({q_hat(1), q_hat(2), q_hat(3)});
  // ∂y/∂s = 2 s d - 2 (r × d)
  const arma::vec::fixed<3> dy_ds = 2.0 * s * d - 2.0 * arma::cross(r, d);
  // ∂y/∂r = -2 d r^T + 2 (r·d) I + 2 r d^T + 2 s [d]_×
  // where [d]_× a = d × a, so skew(d) maps a ↦ d×a.
  const double r_dot_d = arma::dot(r, d);
  arma::mat::fixed<3, 3> dy_dr = -2.0 * d * r.t() + 2.0 * r_dot_d * arma::eye(3, 3) +
                                 2.0 * r * d.t() + 2.0 * s * skew3(d);
  J_unit.col(0) = dy_ds;
  J_unit.cols(1, 3) = dy_dr;
  return true;
}

}  // namespace

bool pinhole_projection_jacobian(
  const arma::vec::fixed<3> & m_C,
  const CameraIntrinsics & K,
  arma::mat::fixed<2, 3> & J_pi_out)
{
  if (!is_finite_vec(m_C) || !(K.fx > 0.0) || !(K.fy > 0.0) ||
      !supported_distortion_coeffs(K)) {
    return false;
  }
  const double Z = m_C(2);
  if (!(Z > 0.0) || !std::isfinite(Z)) {
    return false;
  }
  const RadialDomain domain = compute_radial_domain(radial_from_intrinsics(K));
  CameraProjectionJacResult proj;
  // min_depth unused for Jac beyond Z>0 already checked; use tiny positive.
  if (!project_distorted_with_jacobian(
        m_C, K, std::numeric_limits<double>::min(), domain, proj, true) ||
      proj.status != DistortionStatus::Ok) {
    return false;
  }
  J_pi_out = proj.J_proj;
  return true;
}

bool rotated_vector_quaternion_jacobian(
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & d_W,
  arma::mat::fixed<3, 4> & J_rot_out)
{
  if (!is_finite_vec(q) || !is_finite_vec(d_W)) {
    return false;
  }
  arma::vec::fixed<4> q_hat;
  if (!quat_normalize(q, q_hat)) {
    return false;
  }
  arma::mat::fixed<3, 4> J_unit;
  if (!rotated_vector_unit_jacobian(q_hat, d_W, J_unit)) {
    return false;
  }
  arma::mat::fixed<4, 4> J_norm;
  if (!quat_normalize_jacobian(q, J_norm)) {
    return false;
  }
  J_rot_out = J_unit * J_norm;
  return true;
}

bool compute_landmark_projection_jacobians(
  const NavigationState & nav,
  const arma::vec::fixed<3> & m_W,
  const CameraModelConfig & model,
  LandmarkProjectionJacobians & out)
{
  out = LandmarkProjectionJacobians{};
  out.H_R = arma::zeros(2, kNavStateDim);

  LandmarkProjection proj;
  if (!project_landmark(nav, m_W, model, proj)) {
    out.status = proj.status;
    return false;
  }
  if (!projection_is_geometrically_valid(proj.status)) {
    out.status = proj.status;
    out.m_C = proj.m_C;
    return false;
  }

  arma::mat::fixed<3, 3> R_WA;
  if (!rotation_matrix_WB(nav.quaternion(), R_WA)) {
    out.status = ProjectionStatus::InvalidInput;
    return false;
  }
  arma::mat::fixed<3, 3> R_AC;
  if (!camera_to_ahrs_rotation(model.extrinsics, R_AC)) {
    out.status = ProjectionStatus::InvalidCameraModel;
    return false;
  }

  arma::mat::fixed<2, 3> J_pi;
  if (model.radial_domain.valid) {
    CameraProjectionJacResult jproj;
    if (!project_distorted_with_jacobian(
          proj.m_C, model.intrinsics, std::numeric_limits<double>::min(),
          model.radial_domain, jproj, true) ||
        jproj.status != DistortionStatus::Ok) {
      out.status = ProjectionStatus::InvalidDepth;
      return false;
    }
    J_pi = jproj.J_proj;
  } else if (!pinhole_projection_jacobian(proj.m_C, model.intrinsics, J_pi)) {
    out.status = ProjectionStatus::InvalidDepth;
    return false;
  }

  const arma::vec::fixed<3> d_W = m_W - nav.position_world();
  arma::mat::fixed<3, 4> J_rot;
  if (!rotated_vector_quaternion_jacobian(nav.quaternion(), d_W, J_rot)) {
    out.status = ProjectionStatus::InvalidInput;
    return false;
  }

  const arma::mat::fixed<3, 3> R_AC_t = R_AC.t();
  const arma::mat::fixed<3, 3> R_WA_t = R_WA.t();
  const arma::mat::fixed<2, 3> H_m = J_pi * R_AC_t * R_WA_t;
  const arma::mat::fixed<2, 3> H_p = -H_m;
  const arma::mat::fixed<2, 4> H_q = J_pi * R_AC_t * J_rot;

  out.status = proj.status;
  out.pixel = proj.pixel;
  out.m_C = proj.m_C;
  out.J_pi = J_pi;
  out.J_rot = J_rot;
  out.H_q = H_q;
  out.H_p = H_p;
  out.H_m = H_m;
  out.H_R.cols(kQuatIdx0, kQuatIdx0 + kQuatDim - 1) = H_q;
  out.H_R.cols(kPosIdx0, kPosIdx0 + kPosDim - 1) = H_p;
  return true;
}

}  // namespace nam
