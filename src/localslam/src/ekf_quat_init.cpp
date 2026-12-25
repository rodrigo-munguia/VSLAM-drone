#include "ekf_quat_init.hpp"

#include "ekf_Jacobians.hpp"
#include "ekf_quat_visual.hpp"
#include "../../common/Transforms/quaternion_math.hpp"

#include <cmath>

namespace localslam
{
namespace
{

bool quat_Rc2n(
  const arma::vec & x,
  const arma::mat & Rc2r,
  arma::mat::fixed<3, 3> & Rn2r,
  arma::mat::fixed<3, 3> & Rr2n,
  arma::mat & Rc2n)
{
  if (!rn2r_from_quaternion_state(x, Rn2r)) {
    return false;
  }
  Rr2n = Rn2r.t();
  Rc2n = Rr2n * Rc2r;
  return true;
}

void normalize_bearing_jacobian(
  const arma::vec::fixed<3> & hn,
  arma::mat::fixed<3, 3> & dm_dhn)
{
  const double hn_norm = arma::norm(hn);
  const double hn1 = hn(0), hn2 = hn(1), hn3 = hn(2);
  const double rhn = std::pow(hn1 * hn1 + hn2 * hn2 + hn3 * hn3, 1.5);
  arma::rowvec::fixed<3> dnormhn_dhn = {-hn1 / rhn, -hn2 / rhn, -hn3 / rhn};
  dm_dhn = hn * dnormhn_dhn + arma::eye(3, 3) * (1.0 / hn_norm);
}

}  // namespace

bool init_landmark_horizontal_quat(
  const cv::Point2d & uvd,
  const arma::vec & x,
  CAM & camera_parameters,
  const arma::mat & Rc2r,
  const arma::vec::fixed<3> & t_c2r,
  double range_eff,
  arma::vec::fixed<3> & landmark_out,
  double * lambda_out)
{
  if (x.n_elem < 10) {
    return false;
  }
  arma::mat::fixed<3, 2> dhc_duvd;
  arma::vec::fixed<3> hc =
    Inverse_projection_model(uvd, 1, false, camera_parameters, dhc_duvd);

  arma::mat::fixed<3, 3> Rn2r, Rr2n;
  arma::mat Rc2n;
  if (!quat_Rc2n(x, Rc2r, Rn2r, Rr2n, Rc2n)) {
    return false;
  }
  arma::vec::fixed<3> hn = Rc2n * hc;
  arma::vec::fixed<3> m = hn / arma::norm(hn);
  arma::vec::fixed<3> vn = Rc2n * arma::vec::fixed<3>({0.0, 0.0, 1.0});
  double lambda = 0.0;
  if (!range_horizontal_plane_lambda(m, vn, range_eff, &lambda)) {
    return false;
  }
  landmark_out = lambda * m + (Rr2n * t_c2r + x.subvec(7, 9));
  if (lambda_out != nullptr) {
    *lambda_out = lambda;
  }
  return landmark_out.is_finite();
}

bool init_landmark_ray_depth_quat(
  const cv::Point2d & uvd,
  const arma::vec & x,
  CAM & camera_parameters,
  const arma::mat & Rc2r,
  const arma::vec::fixed<3> & t_c2r,
  double depth,
  arma::vec::fixed<3> & landmark_out)
{
  if (x.n_elem < 10 || !std::isfinite(depth)) {
    return false;
  }
  arma::mat::fixed<3, 2> dhc_duvd;
  arma::vec::fixed<3> hc =
    Inverse_projection_model(uvd, 1, false, camera_parameters, dhc_duvd);

  arma::mat::fixed<3, 3> Rn2r, Rr2n;
  arma::mat Rc2n;
  if (!quat_Rc2n(x, Rc2r, Rn2r, Rr2n, Rc2n)) {
    return false;
  }
  arma::vec::fixed<3> hn = Rc2n * hc;
  arma::vec::fixed<3> m = hn / arma::norm(hn);
  landmark_out = depth * m + (Rr2n * t_c2r + x.subvec(7, 9));
  return landmark_out.is_finite();
}

bool Jac_q_init_feat_wr_horizontal(
  cv::Point2d uvd,
  const arma::vec & x,
  CAM & camera_parameters,
  arma::mat & Rc2r,
  arma::vec::fixed<3> & t_c2r,
  double range_eff,
  arma::mat::fixed<3, 13> & dy_dx,
  arma::mat::fixed<3, 3> & dy_duvr)
{
  dy_dx.zeros();
  dy_duvr.zeros();
  if (x.n_elem < 13 || !x.is_finite()) {
    return false;
  }

  arma::mat::fixed<3, 2> dhc_duvd;
  arma::vec::fixed<3> hc =
    Inverse_projection_model(uvd, 1, true, camera_parameters, dhc_duvd);

  arma::mat::fixed<3, 3> Rn2r, Rr2n;
  arma::mat Rc2n;
  if (!quat_Rc2n(x, Rc2r, Rn2r, Rr2n, Rc2n)) {
    return false;
  }

  const arma::vec::fixed<4> q = x.subvec(0, 3);
  arma::vec::fixed<3> hn = Rc2n * hc;
  const double hn_norm = arma::norm(hn);
  if (!(hn_norm > 0.0)) {
    return false;
  }
  arma::vec::fixed<3> m = hn / hn_norm;

  arma::vec::fixed<3> e_z_cam = {0.0, 0.0, 1.0};
  arma::vec::fixed<3> vn = Rc2n * e_z_cam;
  const double mz = m(2);
  const double vz = vn(2);
  double lambda = 0.0;
  if (!range_horizontal_plane_lambda(m, vn, range_eff, &lambda)) {
    return false;
  }

  arma::mat::fixed<3, 3> dm_dhn;
  normalize_bearing_jacobian(hn, dm_dhn);

  // hn = R(q)^T * (Rc2r hc), vn = R(q)^T * (Rc2r e_z)
  arma::vec::fixed<3> P_r = Rc2r * hc;
  arma::mat::fixed<3, 4> dhn_dq;
  if (!common::rotated_vector_R_transpose_quaternion_jacobian(q, P_r, dhn_dq)) {
    return false;
  }
  arma::vec::fixed<3> P_opt = Rc2r * e_z_cam;
  arma::mat::fixed<3, 4> dvn_dq;
  if (!common::rotated_vector_R_transpose_quaternion_jacobian(q, P_opt, dvn_dq)) {
    return false;
  }
  arma::mat::fixed<3, 4> dm_dq = dm_dhn * dhn_dq;

  const double inv_mz2 = 1.0 / (mz * mz);
  arma::rowvec::fixed<4> dlambda_dq =
    range_eff * inv_mz2 * (mz * dvn_dq.row(2) - vz * dm_dq.row(2));

  arma::mat::fixed<3, 4> dRr2n_tc_dq;
  if (!common::rotated_vector_R_transpose_quaternion_jacobian(
        q, t_c2r, dRr2n_tc_dq)) {
    return false;
  }

  arma::mat::fixed<3, 4> dP_dq =
    dRr2n_tc_dq + m * dlambda_dq + lambda * dm_dq;

  dy_dx.cols(0, 3) = dP_dq;
  dy_dx.cols(7, 9) = arma::eye(3, 3);

  arma::mat::fixed<3, 2> dhn_duv = Rc2n * dhc_duvd;
  arma::mat::fixed<3, 2> dm_duv = dm_dhn * dhn_duv;
  arma::rowvec::fixed<2> dlambda_duv =
    (-range_eff * vz * inv_mz2) * dm_duv.row(2);
  arma::mat::fixed<3, 2> dP_duv = m * dlambda_duv + lambda * dm_duv;

  dy_duvr.cols(0, 1) = dP_duv;
  dy_duvr.col(2) = (vz / mz) * m;
  return dy_dx.is_finite() && dy_duvr.is_finite();
}

bool Jac_q_init_feat_func(
  cv::Point2d uvd,
  const arma::vec & x,
  CAM & camera_parameters,
  arma::mat & Rc2r,
  arma::vec::fixed<3> & t_c2r,
  double depth,
  arma::mat::fixed<3, 13> & dy_dx,
  arma::mat::fixed<3, 3> & dy_duvr)
{
  dy_dx.zeros();
  dy_duvr.zeros();
  if (x.n_elem < 13 || !x.is_finite() || !std::isfinite(depth)) {
    return false;
  }

  arma::mat::fixed<3, 2> dhc_duvd;
  arma::vec::fixed<3> hc =
    Inverse_projection_model(uvd, 1, true, camera_parameters, dhc_duvd);

  arma::mat::fixed<3, 3> Rn2r, Rr2n;
  arma::mat Rc2n;
  if (!quat_Rc2n(x, Rc2r, Rn2r, Rr2n, Rc2n)) {
    return false;
  }

  const arma::vec::fixed<4> q = x.subvec(0, 3);
  arma::vec::fixed<3> hn = Rc2n * hc;
  const double hn_norm = arma::norm(hn);
  if (!(hn_norm > 0.0)) {
    return false;
  }
  arma::vec::fixed<3> m = hn / hn_norm;

  arma::mat::fixed<3, 3> dm_dhn;
  normalize_bearing_jacobian(hn, dm_dhn);

  arma::mat::fixed<3, 3> dP_dhn = depth * dm_dhn;

  arma::vec::fixed<3> P_r = Rc2r * hc;
  arma::mat::fixed<3, 4> dhn_dq;
  if (!common::rotated_vector_R_transpose_quaternion_jacobian(q, P_r, dhn_dq)) {
    return false;
  }
  arma::mat::fixed<3, 4> dRr2n_tc_dq;
  if (!common::rotated_vector_R_transpose_quaternion_jacobian(
        q, t_c2r, dRr2n_tc_dq)) {
    return false;
  }

  // OPT-A4: use ∂(Rr2n p)/∂q (= R^T rotated-vector Jac), not Rn2r.
  arma::mat::fixed<3, 4> dP_dq = dP_dhn * dhn_dq + dRr2n_tc_dq;

  dy_dx.cols(0, 3) = dP_dq;
  dy_dx.cols(7, 9) = arma::eye(3, 3);

  dy_duvr.cols(0, 1) = dP_dhn * Rc2n * dhc_duvd;
  dy_duvr.col(2) = m;
  return dy_dx.is_finite() && dy_duvr.is_finite();
}

}  // namespace localslam
