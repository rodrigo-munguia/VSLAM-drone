#include "ros/vmt_node_params.hpp"

#include "quat_math.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace vmt
{
namespace
{

PositionInputMode parse_position_mode(const std::string & s)
{
  if (s == "complete_xyz" || s == "xyz") {
    return PositionInputMode::CompleteXyz;
  }
  if (s == "split_xy_z" || s == "split") {
    return PositionInputMode::SplitXyZ;
  }
  throw std::invalid_argument("unknown position_input_mode: " + s);
}

ExtrinsicsSource parse_extrinsics_source(const std::string & s)
{
  if (s == "tf_static" || s == "tf") {
    return ExtrinsicsSource::TfStatic;
  }
  if (s == "configured") {
    return ExtrinsicsSource::Configured;
  }
  throw std::invalid_argument("unknown extrinsics_source: " + s);
}

NavigationReferenceOriginPolicy parse_nav_origin(const std::string & s)
{
  if (s == "consistent_enu_world" || s == "identity") {
    return NavigationReferenceOriginPolicy::ConsistentEnuWorld;
  }
  if (s == "explicit_vertical_offset") {
    return NavigationReferenceOriginPolicy::ExplicitVerticalOffset;
  }
  throw std::invalid_argument("unknown nav_reference_origin_policy: " + s);
}

ConfirmationPolicy parse_confirmation_policy(const std::string & s)
{
  if (s == "evidence") {
    return ConfirmationPolicy::Evidence;
  }
  if (s == "legacy_count") {
    return ConfirmationPolicy::LegacyCount;
  }
  throw std::invalid_argument("unknown confirmation_policy: " + s);
}

ArucoCornerRefine parse_corner_refine(const std::string & s)
{
  if (s == "none") {
    return ArucoCornerRefine::None;
  }
  if (s == "subpix") {
    return ArucoCornerRefine::Subpix;
  }
  if (s == "adaptive_subpix") {
    return ArucoCornerRefine::AdaptiveSubpix;
  }
  throw std::invalid_argument("unknown aruco_corner_refine: " + s);
}

EmptyFramePolicy parse_empty_frame(const std::string & s)
{
  if (s == "allow") {
    return EmptyFramePolicy::Allow;
  }
  if (s == "reject") {
    return EmptyFramePolicy::Reject;
  }
  throw std::invalid_argument("unknown empty_frame_policy: " + s);
}

}  // namespace

const char * to_string(PositionInputMode mode)
{
  switch (mode) {
    case PositionInputMode::CompleteXyz: return "complete_xyz";
    case PositionInputMode::SplitXyZ: return "split_xy_z";
  }
  return "unknown";
}

const char * to_string(ExtrinsicsSource source)
{
  switch (source) {
    case ExtrinsicsSource::TfStatic: return "tf_static";
    case ExtrinsicsSource::Configured: return "configured";
  }
  return "unknown";
}

const char * to_string(NavigationReferenceOriginPolicy policy)
{
  switch (policy) {
    case NavigationReferenceOriginPolicy::ConsistentEnuWorld:
      return "consistent_enu_world";
    case NavigationReferenceOriginPolicy::ExplicitVerticalOffset:
      return "explicit_vertical_offset";
  }
  return "unknown";
}

VmtNodeParams declare_and_load_params(rclcpp::Node & node)
{
  VmtNodeParams p;

  auto decl = [&](const std::string & name, auto default_value) {
    if (!node.has_parameter(name)) {
      node.declare_parameter(name, default_value);
    }
  };

  decl("attitude_topic", p.attitude_topic);
  decl("position_xyz_topic", p.position_xyz_topic);
  decl("position_xy_topic", p.position_xy_topic);
  decl("altitude_topic", p.altitude_topic);
  decl("image_topic", p.image_topic);
  decl("camera_info_topic", p.camera_info_topic);
  decl("position_input_mode", std::string("split_xy_z"));

  decl("map_frame_id", p.frames.expected_map_frame);
  decl("body_frame_id", p.frames.expected_body_frame);
  decl("optical_frame_id", p.frames.expected_optical_frame);
  decl("empty_frame_policy", std::string("allow"));
  decl("tf_body_frame", p.tf_body_frame);
  decl("tf_optical_frame", p.tf_optical_frame);

  decl("extrinsics_source", std::string("tf_static"));
  decl("extrinsics_p_bc_x", p.extrinsics_p_bc_x);
  decl("extrinsics_p_bc_y", p.extrinsics_p_bc_y);
  decl("extrinsics_p_bc_z", p.extrinsics_p_bc_z);
  decl("extrinsics_q_bc_w", p.extrinsics_q_bc_w);
  decl("extrinsics_q_bc_x", p.extrinsics_q_bc_x);
  decl("extrinsics_q_bc_y", p.extrinsics_q_bc_y);
  decl("extrinsics_q_bc_z", p.extrinsics_q_bc_z);

  decl("nav_reference_origin_policy", std::string("consistent_enu_world"));
  decl("vertical_reference_offset_m", p.vertical_reference_offset_m);

  decl("nav_buffer_max_samples", static_cast<int>(p.nav_buffer.max_samples));
  decl("nav_max_interval_ns", static_cast<std::int64_t>(p.nav_buffer.max_interval_ns));
  decl("pending_image_max", static_cast<int>(p.pending_queue.max_pending));
  decl("pending_image_max_wait_ns",
    static_cast<std::int64_t>(p.pending_queue.max_wait_ns));
  decl("split_match_max_pending", static_cast<int>(p.split_matcher.max_pending));
  decl("split_match_max_stamp_delta_ns",
    static_cast<std::int64_t>(p.split_matcher.max_stamp_delta_ns));

  decl("sensor_qos_depth", p.sensor_qos_depth);
  decl("status_log_period_ms", p.status_log_period_ms);
  decl("auto_start", p.auto_start);
  decl("idle_detection_publish_rate_hz", p.idle_detection_publish_rate_hz);

  decl("marker_side_length_m", p.marker_side_length_m);
  decl("aruco_dictionary_id", p.aruco_dictionary_id);
  decl("aruco_corner_refine", std::string("adaptive_subpix"));
  decl("aruco_adaptive_window_beta", p.aruco_adaptive_window_beta);
  decl("aruco_adaptive_window_min", p.aruco_adaptive_window_min);
  decl("aruco_adaptive_window_max", p.aruco_adaptive_window_max);
  decl("enable_nis_gate", p.enable_nis_gate);
  decl("nis_threshold", p.nis_threshold);
  decl("additional_position_noise_xy_m", p.additional_position_noise.xy_m);
  decl("additional_position_noise_z_m", p.additional_position_noise.z_m);
  decl("confirmation_policy", std::string("evidence"));
  decl("confirmation_min_accepted", p.confirmation.min_accepted);
  decl("confirmation_min_duration_s", p.confirmation.min_duration_s);
  decl("confirmation_min_fit_margin_px2", p.confirmation.min_fit_margin_px2);
  decl("confirmation_strong_fit_margin_px2", p.confirmation.strong_fit_margin_px2);
  decl("confirmation_min_viewpoint_deg", p.confirmation.min_viewpoint_deg);
  decl("confirmation_fit_clip_px2", p.confirmation.fit_clip_px2);
  decl("tentative_expiration_enabled", p.tentative_expiration_enabled);
  decl("tentative_max_unsupported_age_s", p.tentative_max_unsupported_age_s);

  decl("detections_enable", p.detections_enable);
  decl("detections_topic", p.detections_topic);
  decl("detections_include_tentative", p.detections_include_tentative);
  decl("detections_frame_id", p.detections_frame_id);
  decl("detections_bbox_thickness_m", p.detections_bbox_thickness_m);
  decl("detections_class_id_4x4_50", p.detections_class_id_4x4_50);
  decl("image_tracks_enable", p.image_tracks_enable);
  decl("image_tracks_topic", p.image_tracks_topic);
  decl("image_tracks_require_subscriber", p.image_tracks_require_subscriber);
  decl("markers_enable", p.markers_enable);
  decl("markers_topic", p.markers_topic);
  decl("markers_require_subscriber", p.markers_require_subscriber);
  decl("markers_covariance_sigma_scale", p.markers_covariance_sigma_scale);
  decl("markers_draw_covariance", p.markers_draw_covariance);
  decl("markers_draw_orientation_uncertainty", p.markers_draw_orientation_uncertainty);
  decl("markers_orientation_uncertainty_max_rad",
    p.markers_orientation_uncertainty_max_rad);
  decl("markers_outline_line_width_m", p.markers_outline_line_width_m);

  decl("frame_diagnostics_enable", p.frame_diagnostics_enable);
  decl("frame_diagnostics_topic", p.frame_diagnostics_topic);

  node.get_parameter("attitude_topic", p.attitude_topic);
  node.get_parameter("position_xyz_topic", p.position_xyz_topic);
  node.get_parameter("position_xy_topic", p.position_xy_topic);
  node.get_parameter("altitude_topic", p.altitude_topic);
  node.get_parameter("image_topic", p.image_topic);
  node.get_parameter("camera_info_topic", p.camera_info_topic);

  std::string mode_s;
  node.get_parameter("position_input_mode", mode_s);
  p.position_input_mode = parse_position_mode(mode_s);

  node.get_parameter("map_frame_id", p.frames.expected_map_frame);
  node.get_parameter("body_frame_id", p.frames.expected_body_frame);
  node.get_parameter("optical_frame_id", p.frames.expected_optical_frame);
  std::string empty_s;
  node.get_parameter("empty_frame_policy", empty_s);
  p.frames.empty_frame_policy = parse_empty_frame(empty_s);
  node.get_parameter("tf_body_frame", p.tf_body_frame);
  node.get_parameter("tf_optical_frame", p.tf_optical_frame);

  std::string ext_s;
  node.get_parameter("extrinsics_source", ext_s);
  p.extrinsics_source = parse_extrinsics_source(ext_s);
  node.get_parameter("extrinsics_p_bc_x", p.extrinsics_p_bc_x);
  node.get_parameter("extrinsics_p_bc_y", p.extrinsics_p_bc_y);
  node.get_parameter("extrinsics_p_bc_z", p.extrinsics_p_bc_z);
  node.get_parameter("extrinsics_q_bc_w", p.extrinsics_q_bc_w);
  node.get_parameter("extrinsics_q_bc_x", p.extrinsics_q_bc_x);
  node.get_parameter("extrinsics_q_bc_y", p.extrinsics_q_bc_y);
  node.get_parameter("extrinsics_q_bc_z", p.extrinsics_q_bc_z);

  std::string origin_s;
  node.get_parameter("nav_reference_origin_policy", origin_s);
  p.nav_reference_origin_policy = parse_nav_origin(origin_s);
  node.get_parameter("vertical_reference_offset_m", p.vertical_reference_offset_m);

  int nav_max = 0;
  node.get_parameter("nav_buffer_max_samples", nav_max);
  p.nav_buffer.max_samples = static_cast<std::size_t>(std::max(1, nav_max));
  std::int64_t nav_interval = 0;
  node.get_parameter("nav_max_interval_ns", nav_interval);
  p.nav_buffer.max_interval_ns = nav_interval;

  int pend_max = 0;
  node.get_parameter("pending_image_max", pend_max);
  p.pending_queue.max_pending = static_cast<std::size_t>(std::max(1, pend_max));
  std::int64_t pend_wait = 0;
  node.get_parameter("pending_image_max_wait_ns", pend_wait);
  p.pending_queue.max_wait_ns = pend_wait;

  int split_max = 0;
  node.get_parameter("split_match_max_pending", split_max);
  p.split_matcher.max_pending = static_cast<std::size_t>(std::max(1, split_max));
  std::int64_t split_delta = 0;
  node.get_parameter("split_match_max_stamp_delta_ns", split_delta);
  p.split_matcher.max_stamp_delta_ns = split_delta;

  if (p.nav_reference_origin_policy ==
    NavigationReferenceOriginPolicy::ConsistentEnuWorld)
  {
    p.vertical_reference_offset_m = 0.0;
  }
  p.split_matcher.vertical_reference_offset_m = p.vertical_reference_offset_m;

  node.get_parameter("sensor_qos_depth", p.sensor_qos_depth);
  node.get_parameter("status_log_period_ms", p.status_log_period_ms);
  node.get_parameter("auto_start", p.auto_start);
  node.get_parameter(
    "idle_detection_publish_rate_hz", p.idle_detection_publish_rate_hz);
  if (!(p.idle_detection_publish_rate_hz >= 0.01 &&
    p.idle_detection_publish_rate_hz <= 1000.0))
  {
    throw std::invalid_argument(
            "idle_detection_publish_rate_hz must be in [0.01, 1000]");
  }
  node.get_parameter("marker_side_length_m", p.marker_side_length_m);
  node.get_parameter("aruco_dictionary_id", p.aruco_dictionary_id);
  std::string refine_s;
  node.get_parameter("aruco_corner_refine", refine_s);
  p.aruco_corner_refine = parse_corner_refine(refine_s);
  node.get_parameter("aruco_adaptive_window_beta", p.aruco_adaptive_window_beta);
  node.get_parameter("aruco_adaptive_window_min", p.aruco_adaptive_window_min);
  node.get_parameter("aruco_adaptive_window_max", p.aruco_adaptive_window_max);
  if (!(p.aruco_adaptive_window_beta > 0.0) || p.aruco_adaptive_window_min < 1 ||
    p.aruco_adaptive_window_max < p.aruco_adaptive_window_min)
  {
    throw std::invalid_argument(
            "aruco_adaptive_window: require beta > 0 and 1 <= min <= max");
  }
  node.get_parameter("enable_nis_gate", p.enable_nis_gate);
  node.get_parameter("nis_threshold", p.nis_threshold);
  node.get_parameter(
    "additional_position_noise_xy_m", p.additional_position_noise.xy_m);
  node.get_parameter(
    "additional_position_noise_z_m", p.additional_position_noise.z_m);
  std::string noise_error;
  if (!validate_additional_position_noise(
      p.additional_position_noise, &noise_error))
  {
    throw std::invalid_argument(noise_error);
  }
  std::string confirmation_s;
  node.get_parameter("confirmation_policy", confirmation_s);
  p.confirmation.policy = parse_confirmation_policy(confirmation_s);
  node.get_parameter(
    "confirmation_min_accepted", p.confirmation.min_accepted);
  node.get_parameter(
    "confirmation_min_duration_s", p.confirmation.min_duration_s);
  node.get_parameter(
    "confirmation_min_fit_margin_px2", p.confirmation.min_fit_margin_px2);
  node.get_parameter(
    "confirmation_strong_fit_margin_px2", p.confirmation.strong_fit_margin_px2);
  node.get_parameter(
    "confirmation_min_viewpoint_deg", p.confirmation.min_viewpoint_deg);
  node.get_parameter(
    "confirmation_fit_clip_px2", p.confirmation.fit_clip_px2);
  std::string confirmation_error;
  if (!validate_confirmation_config(p.confirmation, &confirmation_error)) {
    throw std::invalid_argument(confirmation_error);
  }
  node.get_parameter(
    "tentative_expiration_enabled", p.tentative_expiration_enabled);
  node.get_parameter(
    "tentative_max_unsupported_age_s", p.tentative_max_unsupported_age_s);

  node.get_parameter("detections_enable", p.detections_enable);
  node.get_parameter("detections_topic", p.detections_topic);
  node.get_parameter("detections_include_tentative", p.detections_include_tentative);
  node.get_parameter("detections_frame_id", p.detections_frame_id);
  node.get_parameter("detections_bbox_thickness_m", p.detections_bbox_thickness_m);
  node.get_parameter("detections_class_id_4x4_50", p.detections_class_id_4x4_50);
  node.get_parameter("image_tracks_enable", p.image_tracks_enable);
  node.get_parameter("image_tracks_topic", p.image_tracks_topic);
  node.get_parameter(
    "image_tracks_require_subscriber", p.image_tracks_require_subscriber);
  node.get_parameter("markers_enable", p.markers_enable);
  node.get_parameter("markers_topic", p.markers_topic);
  node.get_parameter("markers_require_subscriber", p.markers_require_subscriber);
  node.get_parameter(
    "markers_covariance_sigma_scale", p.markers_covariance_sigma_scale);
  node.get_parameter("markers_draw_covariance", p.markers_draw_covariance);
  node.get_parameter(
    "markers_draw_orientation_uncertainty", p.markers_draw_orientation_uncertainty);
  node.get_parameter(
    "markers_orientation_uncertainty_max_rad",
    p.markers_orientation_uncertainty_max_rad);
  node.get_parameter(
    "markers_outline_line_width_m", p.markers_outline_line_width_m);

  node.get_parameter("frame_diagnostics_enable", p.frame_diagnostics_enable);
  node.get_parameter("frame_diagnostics_topic", p.frame_diagnostics_topic);

  return p;
}

CameraExtrinsics configured_extrinsics(const VmtNodeParams & p)
{
  CameraExtrinsics e;
  e.p_BC = Vec3d(
    p.extrinsics_p_bc_x, p.extrinsics_p_bc_y, p.extrinsics_p_bc_z);
  e.q_BC = Quatd(
    p.extrinsics_q_bc_w, p.extrinsics_q_bc_x, p.extrinsics_q_bc_y,
    p.extrinsics_q_bc_z);
  Quatd qn;
  if (!quat_normalize(e.q_BC, qn)) {
    e.q_BC = quat_identity();
  } else {
    e.q_BC = qn;
  }
  return e;
}

VmtProcessorConfig processor_config_from_params(const VmtNodeParams & p)
{
  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = p.marker_side_length_m;
  cfg.detector.dictionary_id = p.aruco_dictionary_id;
  cfg.detector.corner_refine = p.aruco_corner_refine;
  cfg.detector.adaptive_window_beta = p.aruco_adaptive_window_beta;
  cfg.detector.adaptive_window_min = p.aruco_adaptive_window_min;
  cfg.detector.adaptive_window_max = p.aruco_adaptive_window_max;
  cfg.track_manager.candidate_selection.enable_nis_gate = p.enable_nis_gate;
  cfg.track_manager.candidate_selection.nis_threshold = p.nis_threshold;
  cfg.additional_position_noise = p.additional_position_noise;
  cfg.track_manager.confirmation = p.confirmation;
  cfg.track_manager.tentative_expiration_enabled =
    p.tentative_expiration_enabled;
  cfg.track_manager.tentative_max_unsupported_age_s =
    p.tentative_max_unsupported_age_s;
  return cfg;
}

DetectionReportingConfig detection_config_from_params(const VmtNodeParams & p)
{
  DetectionReportingConfig c;
  c.output_frame_id = p.detections_frame_id;
  c.marker_side_length_m = p.marker_side_length_m;
  c.bbox_thickness_m = p.detections_bbox_thickness_m;
  c.include_tentative = p.detections_include_tentative;
  c.class_id_4x4_50 = p.detections_class_id_4x4_50;
  return c;
}

VisualizationConfig visualization_config_from_params(const VmtNodeParams & p)
{
  VisualizationConfig c;
  c.output_frame_id = p.detections_frame_id;
  c.optical_frame_id = p.frames.expected_optical_frame;
  c.marker_side_length_m = p.marker_side_length_m;
  c.covariance_sigma_scale = p.markers_covariance_sigma_scale;
  c.draw_covariance_ellipsoid = p.markers_draw_covariance;
  c.draw_orientation_uncertainty = p.markers_draw_orientation_uncertainty;
  c.orientation_uncertainty_max_rad = p.markers_orientation_uncertainty_max_rad;
  c.outline_line_width_m = p.markers_outline_line_width_m;
  c.draw_predicted_tracks = true;
  return c;
}

}  // namespace vmt
