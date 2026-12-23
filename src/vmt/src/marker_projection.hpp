#ifndef VMT_MARKER_PROJECTION_HPP
#define VMT_MARKER_PROJECTION_HPP

// Diagnostic geometric projection of a maintained marker pose into a
// calibrated camera image (VMT-IMPL-A6c). Occlusion is not modelled;
// projection ≠ actual visibility. Does not restrict detection.

#include "camera_calibration.hpp"
#include "marker_identity.hpp"
#include "nav_types.hpp"

#include <opencv2/core.hpp>

#include <array>
#include <string>

namespace vmt
{

enum class ProjectionStatus
{
  Ok = 0,
  InvalidIdentity,
  InvalidPose,
  InvalidCalibration,
  InvalidMarkerSize,
  TransformFailure,
};

enum class ProjectionFovStatus
{
  Unknown = 0,       // image dimensions unavailable
  FullyInside,
  PartiallyInside,
  FullyOutside,
  BehindCamera,
};

struct MarkerProjectionResult
{
  ProjectionStatus status = ProjectionStatus::TransformFailure;
  std::string message;
  MarkerIdentity identity;
  Timestamp stamp = 0;

  cv::Point2d centre_uv{0.0, 0.0};
  std::array<cv::Point2d, 4> corners_uv{};
  std::array<double, 4> corner_depth_C{{0, 0, 0, 0}};
  double centre_depth_C = 0.0;

  bool all_positive_depth = false;
  bool any_behind_camera = false;
  ProjectionFovStatus fov = ProjectionFovStatus::Unknown;
};

// Project marker object corners using:
//   p_Cj = R_MCᵀ (p_MA + R_MA p_Aj − p_MC)
// then calibrated projectPoints. Diagnostic only.
ProjectionStatus project_marker_pose(
  const MarkerIdentity & identity,
  Timestamp stamp,
  const Vec3d & p_MA,
  const Quatd & q_MA,
  const CameraPose & camera,
  const CameraCalibration & calibration,
  double marker_side_length,
  MarkerProjectionResult & out);

}  // namespace vmt

#endif  // VMT_MARKER_PROJECTION_HPP
