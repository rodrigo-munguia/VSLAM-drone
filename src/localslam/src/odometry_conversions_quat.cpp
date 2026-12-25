#include "odometry_conversions.hpp"

#include <array>
#include <cmath>

#include <armadillo>

#include "../../common/Transforms/quaternion_math.hpp"
#include "ekf_quat_attitude.hpp"

namespace localslam
{
namespace odometry
{
namespace
{

bool all_finite(const double * v, int n)
{
  for (int i = 0; i < n; ++i) {
    if (!std::isfinite(v[i])) {
      return false;
    }
  }
  return true;
}

void congruence_D_sym(const double Sin_rm[9], double Sout_rm[9])
{
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      Sout_rm[r * 3 + c] = D_axis[r] * Sin_rm[r * 3 + c] * D_axis[c];
    }
  }
}

void symmetrize6(double A_rm[36])
{
  for (int r = 0; r < 6; ++r) {
    for (int c = r + 1; c < 6; ++c) {
      const double v = 0.5 * (A_rm[r * 6 + c] + A_rm[c * 6 + r]);
      A_rm[r * 6 + c] = v;
      A_rm[c * 6 + r] = v;
    }
  }
}

}  // namespace

bool convert_quat_state_to_public_odometry(
  const double x[13],
  const double P_row_major[13 * 13],
  PublicOdometry & out,
  double psd_eig_tol)
{
  out = PublicOdometry{};
  if (!all_finite(x, 13) || !all_finite(P_row_major, 13 * 13)) {
    out.reject_reason = "non-finite state or covariance";
    return false;
  }

  arma::vec::fixed<4> q({x[0], x[1], x[2], x[3]});
  arma::vec::fixed<4> qn;
  if (!common::quat_normalize(q, qn)) {
    out.reject_reason = "invalid quaternion";
    return false;
  }

  arma::mat::fixed<3, 3> Rn2r;
  if (!common::rotation_matrix_body_to_nav(qn, Rn2r)) {
    out.reject_reason = "failed to form Rn2r";
    return false;
  }
  double Rn2r_cm[9];
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      Rn2r_cm[c * 3 + r] = Rn2r(r, c);
    }
  }
  double Rr2n_cm[9];
  transpose3_cm(Rn2r_cm, Rr2n_cm);
  double R_pub_cm[9];
  congruence_D(Rr2n_cm, R_pub_cm);
  if (!dcm_to_quat_wxyz(R_pub_cm, out.quat_wxyz)) {
    out.reject_reason = "quaternion conversion failed";
    return false;
  }

  const double p_int[3] = {x[7], x[8], x[9]};
  const double v_int[3] = {x[10], x[11], x[12]};
  const double w_int[3] = {x[4], x[5], x[6]};
  apply_D(p_int, out.position);
  apply_D(v_int, out.twist_linear);
  apply_D(w_int, out.twist_angular);

  arma::mat::fixed<4, 4> J_norm;
  if (!common::quat_normalize_jacobian(q, J_norm)) {
    out.reject_reason = "normalize jacobian failed";
    return false;
  }
  const arma::mat::fixed<3, 4> J_theta_q =
    2.0 * attitude_vector_selector() *
    common::quat_right_multiply_matrix(common::quat_conjugate(qn)) * J_norm;

  const arma::mat::fixed<3, 3> Rr2n = Rn2r.t();
  arma::mat::fixed<3, 4> J_pub;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 4; ++c) {
      double s = 0.0;
      for (int k = 0; k < 3; ++k) {
        s += Rr2n(r, k) * J_theta_q(k, c);
      }
      J_pub(r, c) = D_axis[r] * s;
    }
  }

  arma::mat::fixed<4, 4> P_qq;
  arma::mat::fixed<3, 4> P_pq;
  arma::mat::fixed<3, 3> Pp_rm_a, Pw_rm_a, Pv_rm_a, Pwv_rm_a;
  for (int r = 0; r < 4; ++r) {
    for (int c = 0; c < 4; ++c) {
      P_qq(r, c) = P_row_major[r * 13 + c];
    }
  }
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 4; ++c) {
      P_pq(r, c) = P_row_major[(7 + r) * 13 + c];
    }
    for (int c = 0; c < 3; ++c) {
      Pp_rm_a(r, c) = P_row_major[(7 + r) * 13 + (7 + c)];
      Pw_rm_a(r, c) = P_row_major[(4 + r) * 13 + (4 + c)];
      Pv_rm_a(r, c) = P_row_major[(10 + r) * 13 + (10 + c)];
      Pwv_rm_a(r, c) = P_row_major[(4 + r) * 13 + (10 + c)];
    }
  }

  const arma::mat::fixed<3, 3> Sr = J_pub * P_qq * J_pub.t();
  arma::mat::fixed<3, 3> Spr = P_pq * J_pub.t();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      Spr(r, c) = D_axis[r] * Spr(r, c);
    }
  }

  double Pp_rm[9], Pp_pub[9];
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      Pp_rm[r * 3 + c] = Pp_rm_a(r, c);
    }
  }
  congruence_D_sym(Pp_rm, Pp_pub);

  std::array<double, 36> pose{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      pose[r * 6 + c] = Pp_pub[r * 3 + c];
      pose[r * 6 + (c + 3)] = Spr(r, c);
      pose[(r + 3) * 6 + c] = Spr(c, r);
      pose[(r + 3) * 6 + (c + 3)] = Sr(r, c);
    }
  }
  symmetrize6(pose.data());

  double Pw_rm[9], Pv_rm[9], Pw_pub[9], Pv_pub[9], Pwv_rm[9];
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      Pw_rm[r * 3 + c] = Pw_rm_a(r, c);
      Pv_rm[r * 3 + c] = Pv_rm_a(r, c);
      Pwv_rm[r * 3 + c] = Pwv_rm_a(r, c);
    }
  }
  congruence_D_sym(Pw_rm, Pw_pub);
  congruence_D_sym(Pv_rm, Pv_pub);

  std::array<double, 36> twist{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      twist[r * 6 + c] = Pv_pub[r * 3 + c];
      twist[(r + 3) * 6 + (c + 3)] = Pw_pub[r * 3 + c];
      twist[r * 6 + (c + 3)] =
        D_axis[r] * Pwv_rm[c * 3 + r] * D_axis[c];
      twist[(r + 3) * 6 + c] =
        D_axis[r] * Pwv_rm[r * 3 + c] * D_axis[c];
    }
  }
  symmetrize6(twist.data());

  if (!all_finite(pose.data(), 36) || !all_finite(twist.data(), 36)) {
    out.reject_reason = "non-finite mapped covariance";
    return false;
  }
  if (min_eig_sym6(pose.data()) < psd_eig_tol ||
      min_eig_sym6(twist.data()) < psd_eig_tol)
  {
    out.reject_reason = "mapped covariance not positive semidefinite";
    return false;
  }

  out.pose_covariance = pose;
  out.twist_covariance = twist;
  out.valid = true;
  return true;
}

}  // namespace odometry
}  // namespace localslam
