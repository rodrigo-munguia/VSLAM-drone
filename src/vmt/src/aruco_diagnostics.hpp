#ifndef VMT_ARUCO_DIAGNOSTICS_HPP
#define VMT_ARUCO_DIAGNOSTICS_HPP

// Optional visualization helpers for ArUco detections (VMT-IMPL-A2 / A6c).
// Separate from core detection and VmtProcessor::process_frame.
// Does not open GUI windows or publish ROS images.

#include "aruco_observation.hpp"
#include "marker_projection.hpp"

#include <opencv2/core.hpp>

#include <vector>

namespace vmt
{

// Draw marker borders and IDs onto a BGR image (CV_8UC3). Modifies `bgr_inout`
// only. Grayscale inputs should be converted by the caller first.
// Returns false if the canvas is empty or not CV_8UC3.
bool draw_marker_observations(
  cv::Mat & bgr_inout,
  const MarkerObservationList & observations,
  const cv::Scalar & border_color = cv::Scalar(0, 255, 0));

// Optionally overlay rejected OpenCV candidates (magenta by default).
bool draw_rejected_candidates(
  cv::Mat & bgr_inout,
  const std::vector<std::vector<cv::Point2f>> & rejected_corners,
  const cv::Scalar & border_color = cv::Scalar(255, 0, 255));

// Draw predicted marker corners (dashed-style polyline) distinct from detections.
bool draw_marker_projection(
  cv::Mat & bgr_inout,
  const MarkerProjectionResult & projection,
  const cv::Scalar & color = cv::Scalar(255, 180, 0));

}  // namespace vmt

#endif  // VMT_ARUCO_DIAGNOSTICS_HPP
