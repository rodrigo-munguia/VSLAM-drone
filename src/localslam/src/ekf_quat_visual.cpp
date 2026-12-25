#include "ekf_quat_visual.hpp"

#include "../../common/Transforms/quaternion_math.hpp"

namespace localslam
{

bool rn2r_from_quaternion_state(
  const arma::vec & x,
  arma::mat::fixed<3, 3> & Rn2r_out)
{
  if (x.n_elem < 4 || !x.is_finite()) {
    return false;
  }
  const arma::vec::fixed<4> q = x.subvec(0, 3);
  return common::rotation_matrix_body_to_nav(q, Rn2r_out);
}

bool project_landmark_uv_quat(
  const arma::vec::fixed<3> & pxyz,
  const arma::vec & x,
  CAM & camera_parameters,
  const arma::mat & Rr2c,
  const arma::vec::fixed<3> & t_c2r,
  arma::vec::fixed<2> & uv_out,
  arma::mat::fixed<2, 3> * duv_dPc_out)
{
  arma::mat::fixed<3, 3> Rn2r;
  if (!rn2r_from_quaternion_state(x, Rn2r)) {
    return false;
  }
  if (x.n_elem < 10) {
    return false;
  }
  const arma::mat::fixed<3, 3> Rn2c = Rr2c * Rn2r;
  const arma::vec::fixed<3> pnr = pxyz - x.subvec(7, 9);
  const arma::vec::fixed<3> pc = Rn2c * pnr - Rr2c * t_c2r;

  arma::mat::fixed<2, 3> duv_dPc;
  const bool want_jac = (duv_dPc_out != nullptr);
  const cv::Point2d uvd =
    Projection_model(pc, 1, want_jac, camera_parameters, duv_dPc);
  if (uvd.x < 0.0 && uvd.y < 0.0) {
    return false;
  }
  uv_out(0) = uvd.x;
  uv_out(1) = uvd.y;
  if (duv_dPc_out != nullptr) {
    *duv_dPc_out = duv_dPc;
  }
  return true;
}

bool Jac_q_uv_XYZ(
  const arma::vec::fixed<3> & pxyz,
  const arma::vec & x,
  CAM & camera_parameters,
  arma::mat & Rr2c,
  arma::vec::fixed<3> & t_c2r,
  arma::mat::fixed<2, 13> & duv_dx,
  arma::mat::fixed<2, 3> & duv_dy,
  bool Visual_update_attitude_update)
{
  duv_dx.zeros();
  duv_dy.zeros();

  if (x.n_elem < 13 || !x.is_finite() || !pxyz.is_finite()) {
    return false;
  }

  arma::mat::fixed<3, 3> Rn2r;
  if (!rn2r_from_quaternion_state(x, Rn2r)) {
    return false;
  }

  const arma::mat::fixed<3, 3> Rn2c = Rr2c * Rn2r;
  const arma::vec::fixed<3> Tn2r = x.subvec(7, 9);
  const arma::vec::fixed<3> pnr = pxyz - Tn2r;
  const arma::vec::fixed<3> pc = Rn2c * pnr - Rr2c * t_c2r;

  arma::mat::fixed<2, 3> duv_dPc;
  const cv::Point2d uvd =
    Projection_model(pc, 1, true, camera_parameters, duv_dPc);
  if (uvd.x < 0.0 && uvd.y < 0.0) {
    return false;
  }
  if (!duv_dPc.is_finite()) {
    return false;
  }

  arma::mat::fixed<3, 13> dPc_dx;
  dPc_dx.zeros();

  if (Visual_update_attitude_update) {
    // pc = Rr2c * (R(q) * pnr) - Rr2c * t_c2r
    // ∂pc/∂q = Rr2c * ∂(R(q) pnr)/∂q  (A2 rotated_vector_R_quaternion_jacobian)
    const arma::vec::fixed<4> q = x.subvec(0, 3);
    arma::mat::fixed<3, 4> dRpnr_dq;
    if (!common::rotated_vector_R_quaternion_jacobian(q, pnr, dRpnr_dq)) {
      return false;
    }
    dPc_dx.cols(0, 3) = Rr2c * dRpnr_dq;
  }

  dPc_dx.cols(7, 9) = -Rn2c;

  duv_dx = duv_dPc * dPc_dx;
  duv_dy = duv_dPc * Rn2c;
  return duv_dx.is_finite() && duv_dy.is_finite();
}

}  // namespace localslam
