#ifndef NAM_VISUAL_MAPPED_PROJECTION_HPP
#define NAM_VISUAL_MAPPED_PROJECTION_HPP

// Camera-time mapped-landmark projection and exclusion centers (NAM-A3.4b).
// Reuses nam_core project_landmark; does not duplicate camera mathematics.

#include "camera_model.hpp"
#include "camera_time_prior.hpp"
#include "landmark_index.hpp"
#include "nam_config.hpp"
#include "visual/candidate_track_registry.hpp"
#include "visual/detection_mask.hpp"
#include "visual_measurements.hpp"

#include <armadillo>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace nam
{
namespace visual
{

enum class MappedVisibility : std::uint8_t
{
  ValidInsideImage = 0,
  ValidOutsideImage = 1,
  BehindCamera = 2,
  NearZeroDepth = 3,
  InvalidGeometry = 4,
  InvalidDistortionDomain = 5,
  Nonfinite = 6,
  Unreliable = 7,  // geometrically valid but reliability policy failed
};

enum class ProjectionReliability : std::uint8_t
{
  Reliable = 0,
  UnreliableHeuristic = 1,  // fixed heuristic — not a calibrated gate
  Unavailable = 2,
};

struct MappedLandmarkProjection
{
  LandmarkId landmark_id = 0;
  std::optional<TrackId> track_id;
  double u = std::numeric_limits<double>::quiet_NaN();
  double v = std::numeric_limits<double>::quiet_NaN();
  double depth_m = std::numeric_limits<double>::quiet_NaN();
  MappedVisibility visibility = MappedVisibility::InvalidGeometry;
  ProjectionReliability reliability = ProjectionReliability::Unavailable;
  ProjectionStatus geometric_status = ProjectionStatus::InvalidInput;
};

struct MappedProjectionBatch
{
  std::vector<MappedLandmarkProjection> projections;
  std::size_t expected_visible = 0;
  std::size_t valid_inside = 0;
  std::size_t invalid = 0;
  std::size_t unreliable = 0;
};

struct MapExclusionPolicy
{
  // Initial reliability: require ValidInsideImage; no covariance gate yet.
  // Documented limitation: does not use P_zz; heuristic geometric validity only.
  bool require_inside_image = true;
};

// Project authoritative landmark means at the camera-time prior pose.
MappedProjectionBatch project_mapped_landmarks(
  const CameraPriorResult & prior,
  const CameraModelConfig & model,
  const std::vector<LandmarkId> & landmark_ids,
  const std::vector<arma::vec::fixed<3>> & landmark_means,
  const CandidateTrackRegistry * registry = nullptr,
  const MapExclusionPolicy & policy = MapExclusionPolicy{});

// Build ExclusionMask from projection results using exclusion-source precedence:
// active mapped observation → lost/authoritative reliable prediction → none.
ExclusionMask build_mapped_exclusion_mask(
  const CameraFrame & frame,
  const MappedProjectionBatch & projections,
  const CandidateTrackRegistry & registry,
  int radius_px);

const char * to_string(MappedVisibility v);
const char * to_string(ProjectionReliability r);

}  // namespace visual
}  // namespace nam

#endif  // NAM_VISUAL_MAPPED_PROJECTION_HPP
