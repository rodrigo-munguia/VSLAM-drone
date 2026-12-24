#ifndef VMT_ARUCO_OBSERVATION_HPP
#define VMT_ARUCO_OBSERVATION_HPP

// Visual marker observation for the ArUco front-end (VMT-IMPL-A2).
//
// Corner order is exactly OpenCV detectMarkers order (clockwise starting at the
// marker corner that corresponds to object-point P0 in VMT-DESIGN-001 §7.2).
// Corners are never reordered by absolute image position.

#include <array>
#include <vector>

#include <opencv2/core.hpp>

namespace vmt
{

// Outcome of the detector-side adaptive refinement. Decode failures never
// produce an observation, so FellBack always means "decoded, not refined".
enum class CornerRefinement
{
  NotApplied = 0,  // mode is None or an OpenCV-internal method
  Refined,
  FellBack,        // corners are the original decoded corners
};

struct MarkerObservation
{
  int id = -1;
  // Image coordinates in the processed input image (pixels, float).
  // Index 0..3 = OpenCV clockwise corner order for the decoded marker.
  std::array<cv::Point2f, 4> corners{};
  CornerRefinement refinement = CornerRefinement::NotApplied;
  int refinement_window_px = 0;  // half-window; 0 unless Refined
};

using MarkerObservationList = std::vector<MarkerObservation>;

}  // namespace vmt

#endif  // VMT_ARUCO_OBSERVATION_HPP
