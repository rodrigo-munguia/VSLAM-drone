#ifndef EKF_QUAT_VISUAL_HPP
#define EKF_QUAT_VISUAL_HPP

// LSLAM-QUAT-A5: nav→body quaternion visual observation + Jacobians.
// Geometry matches production Jac_e_uv_XYZ / match prediction:
//   pnr = m - r
//   pc  = Rr2c * R(q) * pnr - Rr2c * t_c2r
//   uv  = Projection_model(pc)  (distortion Jac at undistorted uv — OPT-A4)
// Attitude columns use ∂(R(q) pnr)/∂q via common::rotated_vector_R_quaternion_jacobian.
// Does not enable operational quaternion mode. Feature init out of scope.

#include <armadillo>

#include "../../common/Vision/vision.hpp"

namespace localslam
{

/** Rn2r = R(q) from state indices 0–3 (nav→body). */
bool rn2r_from_quaternion_state(
  const arma::vec & x,
  arma::mat::fixed<3, 3> & Rn2r_out);

/**
 * Nominal distorted projection for quaternion attitude.
 * Same geometry as Euler path with Rn2r = R(q).
 * Returns false if q invalid or point behind camera (Projection returns (-1,-1)).
 */
bool project_landmark_uv_quat(
  const arma::vec::fixed<3> & pxyz,
  const arma::vec & x,
  CAM & camera_parameters,
  const arma::mat & Rr2c,
  const arma::vec::fixed<3> & t_c2r,
  arma::vec::fixed<2> & uv_out,
  arma::mat::fixed<2, 3> * duv_dPc_out = nullptr);

/**
 * 2×13 robot + 2×3 landmark visual Jacobians for quaternion state.
 * Layout: cols 0–3 = ∂uv/∂q (zeroed if Visual_update_attitude_update=false),
 * 4–6 / 10–12 = 0, 7–9 = ∂uv/∂p, landmark = ∂uv/∂m.
 */
bool Jac_q_uv_XYZ(
  const arma::vec::fixed<3> & pxyz,
  const arma::vec & x,
  CAM & camera_parameters,
  arma::mat & Rr2c,
  arma::vec::fixed<3> & t_c2r,
  arma::mat::fixed<2, 13> & duv_dx,
  arma::mat::fixed<2, 3> & duv_dy,
  bool Visual_update_attitude_update);

}  // namespace localslam

#endif  // EKF_QUAT_VISUAL_HPP
