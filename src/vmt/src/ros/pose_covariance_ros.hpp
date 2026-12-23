#ifndef VMT_POSE_COVARIANCE_ROS_HPP
#define VMT_POSE_COVARIANCE_ROS_HPP

// Convert VMT 7×7 direct-state covariance to ROS PoseWithCovariance 6×6
// (VMT-IMPL-A7b). Fixed-axis rotational convention per geometry_msgs:
//   (x, y, z, rot_X, rot_Y, rot_Z) in the map/output frame.
//
// With scalar-first unit q and classic E(q)=[-qvᵀ; qw I + [qv×]] (= VMT
// angular_tangent_basis):
//   δθ_A ≈ 2 E(q)ᵀ δq
//   δθ_M = R_MA δθ_A
//   J_ROS = blockdiag(I₃, 2 R_MA E(q)ᵀ)
//   P_ROS = J_ROS P₇ J_ROSᵀ
// Covariance is conditional on the supplied navigation solution.

#include "nav_types.hpp"

#include <opencv2/core.hpp>

#include <array>
#include <string>

namespace vmt
{

struct PoseCovarianceRosResult
{
  bool ok = false;
  std::string message;
  // Row-major 6×6 for geometry_msgs/PoseWithCovariance.covariance.
  std::array<double, 36> covariance{};
  cv::Matx66d P_ros = cv::Matx66d::zeros();
};

bool pose_covariance_7_to_ros6(
  const Quatd & q_MA,
  const cv::Matx<double, 7, 7> & P7,
  PoseCovarianceRosResult & out);

}  // namespace vmt

#endif  // VMT_POSE_COVARIANCE_ROS_HPP
