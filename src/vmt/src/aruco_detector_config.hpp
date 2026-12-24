#ifndef VMT_ARUCO_DETECTOR_CONFIG_HPP
#define VMT_ARUCO_DETECTOR_CONFIG_HPP

// Minimal ArUco detector configuration (VMT-IMPL-A2).
// Dictionary is selected by OpenCV PredefinedDictionaryType value; default is
// DICT_4X4_50. Corner refinement defaults to subpixel; remaining OpenCV
// DetectorParameters stay at OpenCV defaults unless overridden here.

#include <opencv2/aruco.hpp>

namespace vmt
{

enum class ArucoCornerRefine
{
  None = cv::aruco::CORNER_REFINE_NONE,
  Subpix = cv::aruco::CORNER_REFINE_SUBPIX,
  Contour = cv::aruco::CORNER_REFINE_CONTOUR,
  AprilTag = cv::aruco::CORNER_REFINE_APRILTAG,
  // Not an OpenCV method: detectMarkers runs unrefined and ArucoDetector then
  // applies cornerSubPix with a per-marker window (VMT-IMPL-A8b5b0a).
  AdaptiveSubpix = 100,
};

struct ArucoDetectorConfig
{
  // OpenCV predefined dictionary identifier (e.g. cv::aruco::DICT_4X4_50).
  int dictionary_id = cv::aruco::DICT_4X4_50;

  // Production default since VMT-IMPL-A8b5b0b. Subpix with the 5 px window below
  // is the historical default, kept as a regression control.
  ArucoCornerRefine corner_refine = ArucoCornerRefine::AdaptiveSubpix;

  // OpenCV DetectorParameters fields. The window applies to Subpix only.
  int corner_refinement_win_size = 5;
  int corner_refinement_max_iterations = 30;
  double corner_refinement_min_accuracy = 0.1;

  // AdaptiveSubpix only. Half-window (cornerSubPix samples 2w+1 pixels):
  //   w = clamp(floor(beta * shortest_edge_px / modules), min, max)
  // where modules includes the black border (6 for DICT_4X4_50).
  // Iteration and accuracy limits are shared with Subpix.
  double adaptive_window_beta = 0.40;
  int adaptive_window_min = 2;
  int adaptive_window_max = 5;
};

}  // namespace vmt

#endif  // VMT_ARUCO_DETECTOR_CONFIG_HPP
