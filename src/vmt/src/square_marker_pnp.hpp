#ifndef VMT_SQUARE_MARKER_PNP_HPP
#define VMT_SQUARE_MARKER_PNP_HPP

// ROS-independent square-marker camera-relative PnP (VMT-IMPL-A3a).
// Uses cv::solvePnPGeneric(..., SOLVEPNP_IPPE_SQUARE). Retains all
// geometrically valid planar pose candidates; no temporal selection.

#include "aruco_observation.hpp"
#include "camera_calibration.hpp"
#include "pnp_pose.hpp"

#include <vector>

namespace vmt
{

struct SquareMarkerPnpOptions
{
  // If >= 0, mark candidates with RMSE above this (px) as invalid.
  // Default < 0 disables the threshold (still report RMSE).
  double max_reprojection_rmse_px = -1.0;

  // If >= 0, require mean projected edge length at least this (px).
  double min_projected_size_px = -1.0;

  // Camera-frame corner depth must be strictly greater than this (metres).
  double min_corner_depth = 1e-6;
};

class SquareMarkerPnp
{
public:
  explicit SquareMarkerPnp(const SquareMarkerPnpOptions & options = {});

  const SquareMarkerPnpOptions & options() const { return options_; }
  void set_options(const SquareMarkerPnpOptions & options) { options_ = options; }

  // Localize one observation. Independent; no shared mutable pose state.
  LocalizeStatus localize(
    const MarkerObservation & observation,
    const CameraCalibration & calibration,
    double marker_side_length,
    MarkerPoseResult & result) const;

  // Convenience: localize each observation independently (same calib/size).
  void localize_all(
    const MarkerObservationList & observations,
    const CameraCalibration & calibration,
    double marker_side_length,
    std::vector<MarkerPoseResult> & results) const;

private:
  SquareMarkerPnpOptions options_;
};

}  // namespace vmt

#endif  // VMT_SQUARE_MARKER_PNP_HPP
