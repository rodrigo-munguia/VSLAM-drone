#include "ros/pose_covariance_ros.hpp"

#include "direct_pose_ekf.hpp"
#include "quat_math.hpp"

#include <cmath>

namespace vmt
{
namespace
{

bool mat66_finite(const cv::Matx66d & M)
{
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      if (!std::isfinite(M(i, j))) {
        return false;
      }
    }
  }
  return true;
}

bool mat66_symmetric(const cv::Matx66d & M, double tol)
{
  for (int i = 0; i < 6; ++i) {
    for (int j = i + 1; j < 6; ++j) {
      if (std::abs(M(i, j) - M(j, i)) > tol) {
        return false;
      }
    }
  }
  return true;
}

bool mat66_psd(const cv::Matx66d & M, double eig_tol)
{
  cv::Matx66d S = 0.5 * (M + M.t());
  cv::Mat ev;
  if (!cv::eigen(cv::Mat(S), ev)) {
    return false;
  }
  for (int i = 0; i < 6; ++i) {
    if (ev.at<double>(i) < -eig_tol) {
      return false;
    }
  }
  return true;
}

}  // namespace

bool pose_covariance_7_to_ros6(
  const Quatd & q_MA,
  const cv::Matx<double, 7, 7> & P7,
  PoseCovarianceRosResult & out)
{
  out = PoseCovarianceRosResult{};
  Quatd q;
  if (!quat_normalize(q_MA, q)) {
    out.message = "invalid quaternion";
    return false;
  }
  cv::Matx33d R_MA;
  if (!quat_to_rotation_matrix(q, R_MA)) {
    out.message = "rotation matrix failed";
    return false;
  }
  cv::Matx<double, 4, 3> E;
  if (!DirectPoseEkf::angular_tangent_basis(q, E)) {
    out.message = "angular tangent basis failed";
    return false;
  }

  // J_ROS (6×7): blockdiag(I₃, 2 R_MA Eᵀ)
  cv::Matx<double, 6, 7> J = cv::Matx<double, 6, 7>::zeros();
  for (int i = 0; i < 3; ++i) {
    J(i, i) = 1.0;
  }
  const cv::Matx<double, 3, 4> Et2 = 2.0 * E.t();
  const cv::Matx<double, 3, 4> Jang = R_MA * Et2;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 4; ++j) {
      J(3 + i, 3 + j) = Jang(i, j);
    }
  }

  cv::Matx66d P = J * P7 * J.t();
  P = 0.5 * (P + P.t());
  if (!mat66_finite(P)) {
    out.message = "nonfinite P_ros";
    return false;
  }
  if (!mat66_symmetric(P, 1e-9)) {
    out.message = "asymmetric P_ros";
    return false;
  }
  if (!mat66_psd(P, 1e-8)) {
    out.message = "P_ros not PSD";
    return false;
  }

  out.P_ros = P;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      out.covariance[static_cast<std::size_t>(r * 6 + c)] = P(r, c);
    }
  }
  out.ok = true;
  out.message = "ok";
  return true;
}

}  // namespace vmt
