#ifndef EKF_QUAT_INIT_HPP
#define EKF_QUAT_INIT_HPP

// LSLAM-QUAT-A6: nav→body quaternion feature initialization Jacobians.
// Geometry matches production horizontal-plane and delayed ray-depth models:
//   p_C = p + R(q)^T t_c2r
//   hn  = R(q)^T Rc2r hc
//   m   = hn/||hn||
// Horizontal: λ = r_eff * vz/mz,  p = p_C + λ m
// Delayed:    p = p_C + depth * m  (ray-depth uncertainty; triangulated mean separate)
// Attitude derivatives use A2 rotated_vector_R_transpose_quaternion_jacobian.
// Does not enable operational quaternion mode. System init out of scope.

#include <armadillo>
#include <opencv2/core.hpp>

#include "../../common/Vision/vision.hpp"

namespace localslam
{

/** Nominal horizontal-plane landmark (same geometry as Visual_update_e_init_feat_wr). */
bool init_landmark_horizontal_quat(
  const cv::Point2d & uvd,
  const arma::vec & x,
  CAM & camera_parameters,
  const arma::mat & Rc2r,
  const arma::vec::fixed<3> & t_c2r,
  double range_eff,
  arma::vec::fixed<3> & landmark_out,
  double * lambda_out = nullptr);

/** Nominal delayed ray-depth landmark (uncertainty model; not full triangulation). */
bool init_landmark_ray_depth_quat(
  const cv::Point2d & uvd,
  const arma::vec & x,
  CAM & camera_parameters,
  const arma::mat & Rc2r,
  const arma::vec::fixed<3> & t_c2r,
  double depth,
  arma::vec::fixed<3> & landmark_out);

bool Jac_q_init_feat_wr_horizontal(
  cv::Point2d uvd,
  const arma::vec & x,
  CAM & camera_parameters,
  arma::mat & Rc2r,
  arma::vec::fixed<3> & t_c2r,
  double range_eff,
  arma::mat::fixed<3, 13> & dy_dx,
  arma::mat::fixed<3, 3> & dy_duvr);

bool Jac_q_init_feat_func(
  cv::Point2d uvd,
  const arma::vec & x,
  CAM & camera_parameters,
  arma::mat & Rc2r,
  arma::vec::fixed<3> & t_c2r,
  double depth,
  arma::mat::fixed<3, 13> & dy_dx,
  arma::mat::fixed<3, 3> & dy_duvr);

}  // namespace localslam

#endif  // EKF_QUAT_INIT_HPP
