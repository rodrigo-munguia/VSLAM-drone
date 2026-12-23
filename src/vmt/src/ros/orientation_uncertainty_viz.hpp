#ifndef VMT_ORIENTATION_UNCERTAINTY_VIZ_HPP
#define VMT_ORIENTATION_UNCERTAINTY_VIZ_HPP

// First-order directional orientation uncertainty for RViz (VMT-IMPL-A8a3).
// For marker axis a_i in the map frame and fixed-map-axis rotational block
// P_θθ (ROS indices 3:6):
//   Σ_ai = [a_i×] P_θθ [a_i×]^T
// The two tangent-plane principal values parameterize an elliptical cone.
// This is a marginal first-order visualization — not a joint 3-D region.

#include <opencv2/core.hpp>

#include <string>

namespace vmt
{

struct AxisDirectionalUncertainty
{
  bool ok = false;
  std::string message;
  // Principal tangent directions (unit) and variances (rad²).
  cv::Vec3d u1 = cv::Vec3d(0, 0, 0);
  cv::Vec3d u2 = cv::Vec3d(0, 0, 0);
  double lambda1 = 0.0;
  double lambda2 = 0.0;
};

// skew(a) helper exposed for tests.
cv::Matx33d skew_symmetric(const cv::Vec3d & a);

// P_tt is the 3×3 rotational block (map fixed-axis). a must be approximately unit.
bool directional_axis_uncertainty(
  const cv::Vec3d & a,
  const cv::Matx33d & P_tt,
  AxisDirectionalUncertainty & out);

}  // namespace vmt

#endif  // VMT_ORIENTATION_UNCERTAINTY_VIZ_HPP
