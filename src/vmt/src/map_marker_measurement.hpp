#ifndef VMT_MAP_MARKER_MEASUREMENT_HPP
#define VMT_MAP_MARKER_MEASUREMENT_HPP

// Map-frame marker pose measurement for the future direct-state EKF
// (VMT-IMPL-A4b). Ordering z_M = [px, py, pz, qw, qx, qy, qz]^T.

#include "nav_types.hpp"
#include "pnp_pose.hpp"

#include <opencv2/core.hpp>

#include <string>

namespace vmt
{

enum class MapTransformStatus
{
  Ok = 0,
  InvalidPnPPose,
  InvalidCameraPose,
  InvalidTimestamp,
  ConversionFailure,
  InvalidCovariance,
  JacobianFailure,
  NonFiniteResult,
};

struct MapMarkerMeasurement
{
  int marker_id = -1;
  Timestamp stamp = 0;

  Vec3d p_MA = Vec3d(0, 0, 0);       // marker centre in map ENU
  Quatd q_MA = quat_identity();      // marker → map (scalar-first)

  bool pose_valid = false;
  bool covariance_valid = false;

  // R_M = G Σ_PnP Gᵀ  (7×7). Meaningful only if covariance_valid.
  // Expected to be PSD and (approximately) rank-deficient along [0; q_MA].
  cv::Matx<double, 7, 7> covariance = cv::Matx<double, 7, 7>::zeros();

  // Originating PnP quality (copied, not recomputed).
  double reprojection_rmse = 0.0;
  double projected_size_px = 0.0;

  MapTransformStatus status = MapTransformStatus::InvalidPnPPose;
  std::string message;
};

}  // namespace vmt

#endif  // VMT_MAP_MARKER_MEASUREMENT_HPP
