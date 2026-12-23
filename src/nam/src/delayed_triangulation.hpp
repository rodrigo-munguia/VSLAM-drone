#ifndef NAM_DELAYED_TRIANGULATION_HPP
#define NAM_DELAYED_TRIANGULATION_HPP

// Distortion-aware delayed Cartesian triangulation (NAM-A4).

#include "camera_model.hpp"
#include "camera_pose_history.hpp"
#include "timestamp.hpp"

#include <armadillo>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace nam
{

enum class TriangulationStatus : std::uint8_t
{
  Eligible = 0,
  NotEnoughObservations,
  MissingHistoricalPose,
  InsufficientBaseline,
  InsufficientParallax,
  InvalidBearing,
  IllConditionedGeometry,
  InvalidDepth,
  ExcessiveReprojectionError,
  TargetExcluded,
  CapacityUnavailable,
  CalibrationMismatch,
  // NAM-QA-A2a: navigation-derived correspondence inconsistency.
  EpipolarInconsistent,
  PairDepthInconsistent,
  InvalidInput
};

struct TriangulationView
{
  Timestamp acquisition_stamp{0};
  std::uint64_t frame_sequence{0};
  std::uint64_t calibration_generation{0};
  double u = 0.0;
  double v = 0.0;
  bool target_excluded = false;
};

struct TriangulationConfig
{
  int min_observations = 2;
  double min_baseline_m = 0.15;
  double min_parallax_rad = 0.035;  // ~2 deg
  double max_reprojection_error_px = 4.0;
  double min_depth_m = 0.5;
  double max_depth_m = 500.0;
  double conditioning_tol = 1e-8;
  int max_views = 4;
  // NAM-QA-A2a: navigation-derived epipolar gate on selected view pairs.
  // Residual is sin(∠(bearing, epipolar plane)); ≈ angular rad for small angles.
  // Disabled when max_epipolar_sin ≤ 0.
  double max_epipolar_sin = 0.0;
  // Skip epipolar when |t| is below this (pure rotation / hover).
  double min_epipolar_baseline_m = 0.05;
  // Relative depth disagreement between (anchor,current) and (anchor,mid)
  // two-view triangulations. Disabled when ≤ 0.
  double max_pair_depth_rel = 0.0;

  bool is_valid() const;
};

struct TriangulationResult
{
  TriangulationStatus status = TriangulationStatus::InvalidInput;
  arma::vec::fixed<3> position_world = arma::vec::fixed<3>(arma::fill::zeros);
  double parallax_rad = 0.0;
  double baseline_m = 0.0;
  double depth_current_m = 0.0;
  double reprojection_rmse_px = std::numeric_limits<double>::quiet_NaN();
  double max_reprojection_px = std::numeric_limits<double>::quiet_NaN();
  double conditioning = std::numeric_limits<double>::quiet_NaN();
  int contributing_views = 0;
  // Indices into the input view list used for triangulation.
  std::vector<std::size_t> used_view_indices;
};

// World-frame unit bearing from a native pixel + camera pose.
bool world_bearing_from_pixel(
  double u,
  double v,
  const CameraPose & pose,
  const CameraModelConfig & camera,
  arma::vec::fixed<3> & bearing_world_out);

// Select informative views (birth + current, optionally max-parallax mid) and
// triangulate with multi-view linear LS when eligible.
TriangulationResult triangulate_candidate(
  const std::vector<TriangulationView> & views,
  const CameraPoseHistory & poses,
  const CameraModelConfig & camera,
  const TriangulationConfig & cfg);

}  // namespace nam

#endif  // NAM_DELAYED_TRIANGULATION_HPP
