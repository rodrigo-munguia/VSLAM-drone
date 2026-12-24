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
//   R_M = G Σ_PnP Gᵀ + diag(σ_xy², σ_xy², σ_z², 0, 0, 0, 0)
//
// Camera pose is treated as deterministic. The additive position term
// (VMT-IMPL-A8c2, zero by default) is an effective measurement uncertainty set
// by the operator; it does not propagate external navigation covariance.

#include "map_marker_measurement.hpp"
#include "nav_types.hpp"
#include "pnp_covariance.hpp"
#include "pnp_pose.hpp"

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace vmt
{

// Additional map-frame position measurement uncertainty: standard deviations
// in metres, horizontal per axis. Zero gives the visual-only covariance.
struct AdditionalPositionNoise
{
  double xy_m = 0.0;
  double z_m = 0.0;
};

// Both values must be finite and nonnegative.
bool validate_additional_position_noise(
  const AdditionalPositionNoise & noise, std::string * message = nullptr);

class MapPoseTransformer
{
public:
  explicit MapPoseTransformer(const AdditionalPositionNoise & noise = {})
  : noise_(noise) {}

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

private:
  AdditionalPositionNoise noise_;
};

// Flip quaternion sign of a measurement and transform covariance with
// D = blockdiag(I₃, −I₄). Physical pose unchanged.
bool flip_measurement_quaternion_sign(MapMarkerMeasurement & m);

}  // namespace vmt

#endif  // VMT_MAP_POSE_TRANSFORM_HPP
