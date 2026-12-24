#ifndef VMT_VISUALIZATION_HPP
#define VMT_VISUALIZATION_HPP

// Annotated image + RViz MarkerArray helpers (VMT-IMPL-A7b). Outside vmt_core.

#include "camera_calibration.hpp"
#include "marker_track.hpp"
#include "nav_types.hpp"
#include "vmt_processor.hpp"

#include <sensor_msgs/msg/image.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace vmt
{

struct VisualizationConfig
{
  std::string output_frame_id = "odom";
  std::string optical_frame_id = "payload_camera_optical";
  double marker_side_length_m = 1.0;
  // LINE_STRIP width for estimated marker outline (physical square side
  // remains marker_side_length_m). Benchmark default 0.08 m vs GT 0.025 m.
  double outline_line_width_m = 0.02;
  // Position / orientation uncertainty scale k (semiaxis a_i = k√λ_i).
  // Default 1σ; benchmark overlay uses k=2. Not a joint 95% 3-D region.
  double covariance_sigma_scale = 1.0;
  bool draw_predicted_tracks = true;
  bool draw_covariance_ellipsoid = true;
  bool draw_orientation_uncertainty = false;
  // Visualization clip for cone half-angle (does not alter reported covariance).
  double orientation_uncertainty_max_rad = 0.7853981633974483;  // π/4
};

// Build BGR diagnostic overlay (does not mutate `source_gray_or_bgr` layout
// beyond cloning). Returns false if canvas cannot be built.
bool build_annotated_image(
  const cv::Mat & source_image,
  const FrameProcessResult & frame,
  const VmtProcessor & processor,
  const CameraPose & camera,
  const CameraCalibration & calibration,
  const VisualizationConfig & config,
  cv::Mat & bgr_out);

sensor_msgs::msg::Image annotated_image_to_msg(
  const cv::Mat & bgr,
  Timestamp image_stamp_ns,
  const std::string & optical_frame_id);

// RViz markers for maintained tracks. IDs derived from MarkerIdentity hash.
visualization_msgs::msg::MarkerArray tracks_to_marker_array(
  const std::vector<const MarkerTrack *> & tracks,
  const VisualizationConfig & config,
  Timestamp stamp_ns);

// Explicit per-identity DELETE markers for expired / removed tracks (A8b5a).
// Covers outline, axes, text, cov, and orientation-uncertainty namespaces.
visualization_msgs::msg::MarkerArray tracks_to_marker_deletes(
  const std::vector<MarkerIdentity> & identities,
  const VisualizationConfig & config,
  Timestamp stamp_ns);

// DELETEALL marker for reset / empty cleanup.
visualization_msgs::msg::MarkerArray marker_array_delete_all(
  const std::string & frame_id,
  Timestamp stamp_ns);

}  // namespace vmt

#endif  // VMT_VISUALIZATION_HPP
