#ifndef VMT_MAP_POSE_TRANSFORM_HPP
#define VMT_MAP_POSE_TRANSFORM_HPP

// Camera-relative PnP → map-frame pose and covariance (VMT-IMPL-A4b).
//
// Pose:
//   p_MA = p_MC + R_MC t_CA
//   q_MA = q_MC ⊗ q(r_CA)
//
// Covariance (conditional on deterministic camera pose / extrinsics):
//   ξ_C = [r; t],  z_M = [p; q]
//   G = [ 0₃×₃, R_MC ;  G_r, 0₄×₃ ],  G_r = L(q_MC) J_qr
//   R_M = G Σ_PnP Gᵀ
//
// Camera pose is treated as deterministic in this slice (no nav uncertainty).

#include "map_marker_measurement.hpp"
#include "nav_types.hpp"
#include "pnp_covariance.hpp"
#include "pnp_pose.hpp"

#include <opencv2/core.hpp>

#include <vector>

namespace vmt
{

class MapPoseTransformer
{
public:
  // Transform one geometrically valid PnP candidate.
  // If pnp_cov is non-null and valid, also fills R_M; otherwise pose-only.
  MapTransformStatus transform(
    int marker_id,
    Timestamp stamp,
    const PoseCandidate & candidate,
    const CameraPose & camera,
    const PnpCovarianceResult * pnp_cov,
    MapMarkerMeasurement & out) const;

  // Transform all geometrically valid candidates from a MarkerPoseResult.
  void transform_all_valid(
    const MarkerPoseResult & pnp_result,
    Timestamp stamp,
    const CameraPose & camera,
    const std::vector<PnpCovarianceResult> * pnp_covs,
    std::vector<MapMarkerMeasurement> & out) const;

  // Expose building blocks for tests.
  static bool build_transform_jacobian(
    const Vec3d & rvec_CA,
    const Quatd & q_MC,
    const cv::Matx33d & R_MC,
    Quatd & q_CA_out,
    cv::Matx<double, 7, 6> & G_out);
};

// Flip quaternion sign of a measurement and transform covariance with
// D = blockdiag(I₃, −I₄). Physical pose unchanged.
bool flip_measurement_quaternion_sign(MapMarkerMeasurement & m);

}  // namespace vmt

#endif  // VMT_MAP_POSE_TRANSFORM_HPP
