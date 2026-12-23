#include "ahrs_compatibility.hpp"

#include "quaternion_math.hpp"

#include <cmath>

namespace nam
{

bool quaternion_from_ros_xyzw(
  double x, double y, double z, double w,
  arma::vec::fixed<4> & q_WB_out)
{
  arma::vec::fixed<4> q_raw;
  q_raw(0) = w;
  q_raw(1) = x;
  q_raw(2) = y;
  q_raw(3) = z;
  return quat_normalize(q_raw, q_WB_out);
}

bool quaternion_from_ros_rpy(
  double roll, double pitch, double yaw,
  arma::vec::fixed<4> & q_WB_out)
{
  if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)) {
    return false;
  }

  // Intrinsic ZYX / fixed XYZ: q = q_z(yaw) ⊗ q_y(pitch) ⊗ q_x(roll).
  arma::vec::fixed<3> phix, phiy, phiz;
  phix.zeros();
  phiy.zeros();
  phiz.zeros();
  phix(0) = roll;
  phiy(1) = pitch;
  phiz(2) = yaw;

  arma::vec::fixed<4> qx, qy, qz;
  if (!quat_exp_map(phix, qx) || !quat_exp_map(phiy, qy) ||
      !quat_exp_map(phiz, qz)) {
    return false;
  }

  const arma::vec::fixed<4> q = quat_multiply(qz, quat_multiply(qy, qx));
  return quat_normalize(q, q_WB_out);
}

arma::mat::fixed<3, 3> ros_rpy_to_local_angular_jacobian(
  double roll, double pitch, double yaw)
{
  (void)yaw;  // ZYX body-rate map depends on roll and pitch only.
  const double cphi = std::cos(roll);
  const double sphi = std::sin(roll);
  const double cth = std::cos(pitch);
  const double sth = std::sin(pitch);

  // ω_body = M [φ̇, θ̇, ψ̇]ᵀ for ZYX Tait–Bryan (aerospace).
  arma::mat::fixed<3, 3> M;
  M(0, 0) = 1.0;
  M(0, 1) = 0.0;
  M(0, 2) = -sth;
  M(1, 0) = 0.0;
  M(1, 1) = cphi;
  M(1, 2) = cth * sphi;
  M(2, 0) = 0.0;
  M(2, 1) = -sphi;
  M(2, 2) = cth * cphi;
  return M;
}

bool local_angular_covariance_from_ros_rpy(
  double roll, double pitch, double yaw,
  const arma::mat::fixed<3, 3> & R_rpy,
  arma::mat::fixed<3, 3> & R_theta_out)
{
  if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)) {
    return false;
  }
  if (!is_finite_mat(R_rpy)) {
    return false;
  }

  const arma::mat::fixed<3, 3> M =
    ros_rpy_to_local_angular_jacobian(roll, pitch, yaw);
  R_theta_out = M * R_rpy * M.t();
  R_theta_out = 0.5 * (R_theta_out + R_theta_out.t());
  return is_finite_mat(R_theta_out);
}

}  // namespace nam
