#include "ekf_quat_ingress.hpp"

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"

#include <cmath>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace localslam
{

arma::mat::fixed<3, 3> attitude_frame_D()
{
  arma::mat::fixed<3, 3> D;
  D.zeros();
  D(0, 0) = 1.0;
  D(1, 1) = -1.0;
  D(2, 2) = -1.0;
  return D;
}

bool ros_xyzw_to_nav_to_body_quaternion(
  double qx, double qy, double qz, double qw,
  arma::vec::fixed<4> & q_n2b_out)
{
  if (!conversions::quaternion_usable(qx, qy, qz, qw)) {
    return false;
  }
  // ROS WXYZ for common math util (body→fixed).
  arma::vec::fixed<4> q_ros({qw, qx, qy, qz});
  arma::mat::fixed<3, 3> R_FB;
  if (!common::rotation_matrix_body_to_nav(q_ros, R_FB)) {
    return false;
  }
  const arma::mat::fixed<3, 3> D = attitude_frame_D();
  // Rn2r = D * R_FB^T * D  (sensor_conversions.hpp)
  const arma::mat::fixed<3, 3> Rn2r = D * R_FB.t() * D;
  return common::rotation_matrix_to_quaternion(Rn2r, q_n2b_out);
}

bool imu_to_nav_to_body_quaternion(
  const sensor_msgs::msg::Imu & msg,
  arma::vec::fixed<4> & q_n2b_out)
{
  if (conversions::imu_orientation_unavailable(msg)) {
    return false;
  }
  const auto & q = msg.orientation;
  return ros_xyzw_to_nav_to_body_quaternion(q.x, q.y, q.z, q.w, q_n2b_out);
}

bool yaw_from_nav_to_body_quaternion(
  const arma::vec::fixed<4> & q_n2b,
  double & yaw_out)
{
  double roll = 0.0, pitch = 0.0;
  return euler_from_nav_to_body_quaternion(q_n2b, roll, pitch, yaw_out);
}

bool euler_from_nav_to_body_quaternion(
  const arma::vec::fixed<4> & q_n2b,
  double & roll_out, double & pitch_out, double & yaw_out)
{
  arma::mat::fixed<3, 3> Rn2r;
  if (!common::rotation_matrix_body_to_nav(q_n2b, Rn2r)) {
    return false;
  }
  // Invert Euler_to_Ra2b: R = R(roll)R(pitch)R(yaw), column-major layout.
  // R00=cψ cθ, R01=sψ cθ, R02=-sθ; R12=cθ sφ, R22=cθ cφ.
  // Do not use Ra2b_to_Euler_colum_major (yaw sign flipped vs forward map).
  const double R00 = Rn2r(0, 0);
  const double R01 = Rn2r(0, 1);
  const double R02 = Rn2r(0, 2);
  const double R12 = Rn2r(1, 2);
  const double R22 = Rn2r(2, 2);
  pitch_out = std::atan2(-R02, std::sqrt(R00 * R00 + R01 * R01));
  yaw_out = std::atan2(R01, R00);
  roll_out = std::atan2(R12, R22);
  return std::isfinite(roll_out) && std::isfinite(pitch_out) &&
         std::isfinite(yaw_out);
}

bool apply_yaw_home_reference_nav_to_body(
  const arma::vec::fixed<4> & q_n2b,
  double yaw_at_home,
  arma::vec::fixed<4> & q_aligned_out)
{
  arma::mat::fixed<3, 3> Rn2r;
  if (!common::rotation_matrix_body_to_nav(q_n2b, Rn2r)) {
    return false;
  }
  // Euler path: psi' = psi - yaw_at_home with Rn2r = Euler_to_Ra2b(r,p,psi).
  // For LocalSLAM's Euler_to_Ra2b (R = R(roll)R(pitch)R(yaw)):
  //   Rn2r(r,p,ψ−yh) = Rn2r(r,p,ψ) * Euler_to_Ra2b(0,0,−yh)   (right multiply)
  double Rz[9];
  Euler_to_Ra2b_colum_major(0.0, 0.0, -yaw_at_home, Rz);
  const arma::mat::fixed<3, 3> R_yaw(Rz);
  const arma::mat::fixed<3, 3> Rn2r_al = Rn2r * R_yaw;
  return common::rotation_matrix_to_quaternion(Rn2r_al, q_aligned_out);
}

bool imu_to_internal_att_euler(
  const sensor_msgs::msg::Imu & msg,
  conversions::AttObs & att_out)
{
  return conversions::imu_to_internal_att(msg, att_out);
}

}  // namespace localslam
