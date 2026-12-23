#include "marker_projection.hpp"

#include "marker_geometry.hpp"
#include "quat_math.hpp"

#include <opencv2/calib3d.hpp>

#include <cmath>

namespace vmt
{
namespace
{

bool point_in_image(const cv::Point2d & uv, int width, int height)
{
  return uv.x >= 0.0 && uv.y >= 0.0 &&
    uv.x < static_cast<double>(width) &&
    uv.y < static_cast<double>(height);
}

}  // namespace

ProjectionStatus project_marker_pose(
  const MarkerIdentity & identity,
  Timestamp stamp,
  const Vec3d & p_MA,
  const Quatd & q_MA,
  const CameraPose & camera,
  const CameraCalibration & calibration,
  double marker_side_length,
  MarkerProjectionResult & out)
{
  out = MarkerProjectionResult{};
  out.identity = identity;
  out.stamp = stamp;

  if (!identity.valid()) {
    out.status = ProjectionStatus::InvalidIdentity;
    out.message = "invalid marker identity";
    return out.status;
  }
  if (camera.stamp != stamp) {
    out.status = ProjectionStatus::InvalidPose;
    out.message = "camera stamp must match projection stamp";
    return out.status;
  }
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(p_MA[i]) || !std::isfinite(camera.p_MC[i])) {
      out.status = ProjectionStatus::InvalidPose;
      out.message = "non-finite pose";
      return out.status;
    }
  }
  for (int i = 0; i < 4; ++i) {
    if (!std::isfinite(q_MA[i]) || !std::isfinite(camera.q_MC[i])) {
      out.status = ProjectionStatus::InvalidPose;
      out.message = "non-finite quaternion";
      return out.status;
    }
  }

  std::string calib_msg;
  if (!validate_camera_calibration(calibration, &calib_msg)) {
    out.status = ProjectionStatus::InvalidCalibration;
    out.message = calib_msg;
    return out.status;
  }
  std::string size_msg;
  if (!validate_marker_side_length(marker_side_length, &size_msg)) {
    out.status = ProjectionStatus::InvalidMarkerSize;
    out.message = size_msg;
    return out.status;
  }

  cv::Matx33d R_MC;
  cv::Matx33d R_MA;
  if (!quat_to_rotation_matrix(camera.q_MC, R_MC) ||
    !quat_to_rotation_matrix(q_MA, R_MA))
  {
    out.status = ProjectionStatus::TransformFailure;
    out.message = "quaternion to rotation failed";
    return out.status;
  }

  const auto obj = square_marker_object_points(marker_side_length);
  std::vector<cv::Point3d> p_C;
  p_C.reserve(4);
  out.any_behind_camera = false;
  out.all_positive_depth = true;
  for (int i = 0; i < 4; ++i) {
    const Vec3d p_Aj(obj[static_cast<std::size_t>(i)].x,
      obj[static_cast<std::size_t>(i)].y,
      obj[static_cast<std::size_t>(i)].z);
    const Vec3d p_Mj = p_MA + R_MA * p_Aj;
    const Vec3d p_Cj = R_MC.t() * (p_Mj - camera.p_MC);
    p_C.emplace_back(p_Cj[0], p_Cj[1], p_Cj[2]);
    out.corner_depth_C[static_cast<std::size_t>(i)] = p_Cj[2];
    if (!(p_Cj[2] > 0.0)) {
      out.all_positive_depth = false;
      out.any_behind_camera = true;
    }
  }

  const Vec3d p_C_centre = R_MC.t() * (p_MA - camera.p_MC);
  out.centre_depth_C = p_C_centre[2];
  if (!(p_C_centre[2] > 0.0)) {
    out.any_behind_camera = true;
    out.all_positive_depth = false;
  }

  if (out.any_behind_camera) {
    out.fov = ProjectionFovStatus::BehindCamera;
    // Still attempt projection for diagnostics when some corners are in front.
  }

  std::vector<cv::Point2d> img;
  try {
    cv::projectPoints(
      p_C, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), cv::Mat(calibration.K),
      distortion_coeffs_mat(calibration), img);
  } catch (const cv::Exception & ex) {
    out.status = ProjectionStatus::TransformFailure;
    out.message = std::string("projectPoints failed: ") + ex.what();
    return out.status;
  }
  if (img.size() != 4) {
    out.status = ProjectionStatus::TransformFailure;
    out.message = "unexpected projectPoints size";
    return out.status;
  }

  cv::Point2d centre(0, 0);
  for (int i = 0; i < 4; ++i) {
    out.corners_uv[static_cast<std::size_t>(i)] = img[static_cast<std::size_t>(i)];
    centre += img[static_cast<std::size_t>(i)];
  }
  out.centre_uv = centre * 0.25;

  if (calibration.image_width > 0 && calibration.image_height > 0 &&
    !out.any_behind_camera)
  {
    int inside = 0;
    for (int i = 0; i < 4; ++i) {
      if (point_in_image(
          out.corners_uv[static_cast<std::size_t>(i)],
          calibration.image_width, calibration.image_height))
      {
        ++inside;
      }
    }
    if (inside == 4) {
      out.fov = ProjectionFovStatus::FullyInside;
    } else if (inside == 0) {
      out.fov = ProjectionFovStatus::FullyOutside;
    } else {
      out.fov = ProjectionFovStatus::PartiallyInside;
    }
  } else if (!out.any_behind_camera) {
    out.fov = ProjectionFovStatus::Unknown;
  }

  out.status = ProjectionStatus::Ok;
  out.message = "ok";
  return out.status;
}

}  // namespace vmt
