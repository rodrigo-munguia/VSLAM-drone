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
};

struct ArucoDetectorConfig
{
  // OpenCV predefined dictionary identifier (e.g. cv::aruco::DICT_4X4_50).
  int dictionary_id = cv::aruco::DICT_4X4_50;

  // Initial default: subpixel corner refinement (configurable for A/B tests).
  ArucoCornerRefine corner_refine = ArucoCornerRefine::Subpix;

  // Applied when corner_refine != None (OpenCV DetectorParameters fields).
  int corner_refinement_win_size = 5;
  int corner_refinement_max_iterations = 30;
  double corner_refinement_min_accuracy = 0.1;
};

}  // namespace vmt

#endif  // VMT_ARUCO_DETECTOR_CONFIG_HPP
