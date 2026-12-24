#include "vmt_processor.hpp"

#include "marker_geometry.hpp"

#include <cmath>
#include <map>
#include <utility>

namespace vmt
{
namespace
{

void set_msg(std::string * message, const char * text)
{
  if (message != nullptr) {
    *message = text;
  }
}

bool camera_pose_finite(const CameraPose & cam)
{
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(cam.p_MC[i])) {
      return false;
    }
  }
  for (int i = 0; i < 4; ++i) {
    if (!std::isfinite(cam.q_MC[i])) {
      return false;
    }
  }
  const double n2 = cam.q_MC[0] * cam.q_MC[0] + cam.q_MC[1] * cam.q_MC[1] +
    cam.q_MC[2] * cam.q_MC[2] + cam.q_MC[3] * cam.q_MC[3];
  return n2 > 1e-24;
}

}  // namespace

VmtProcessor::VmtProcessor(const VmtProcessorConfig & config)
: config_(config),
  detector_(config.detector),
  pnp_(config.pnp),
  xform_(config.additional_position_noise),
  tracks_(config.track_manager)
{
}

void VmtProcessor::set_config(const VmtProcessorConfig & config)
{
  config_ = config;
  rebuild_components();
}

void VmtProcessor::rebuild_components()
{
  detector_.set_config(config_.detector);
  pnp_.set_options(config_.pnp);
  xform_ = MapPoseTransformer(config_.additional_position_noise);
  tracks_.set_config(config_.track_manager);
}

void VmtProcessor::reset()
{
  tracks_.clear();
  has_processed_frame_ = false;
  last_processed_stamp_ = 0;
}

FrameStatus VmtProcessor::process_frame(
  const cv::Mat & image,
  Timestamp image_stamp,
  const CameraCalibration & calibration,
  const CameraPose & camera,
  FrameProcessResult & result_out,
  std::string * message)
{
  result_out = FrameProcessResult{};
  result_out.stamp = image_stamp;

  std::string size_msg;
  if (!validate_marker_side_length(config_.marker_side_length, &size_msg)) {
    result_out.status = FrameStatus::InvalidConfig;
    result_out.message = size_msg;
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  std::string confirmation_msg;
  if (!validate_confirmation_config(
      config_.track_manager.confirmation, &confirmation_msg))
  {
    result_out.status = FrameStatus::InvalidConfig;
    result_out.message = confirmation_msg;
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  std::string noise_msg;
  if (!validate_additional_position_noise(
      config_.additional_position_noise, &noise_msg))
  {
    result_out.status = FrameStatus::InvalidConfig;
    result_out.message = noise_msg;
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  if (image.empty()) {
    result_out.status = FrameStatus::InvalidImage;
    result_out.message = "empty image";
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }
  if (image.type() != CV_8UC1 && image.type() != CV_8UC3) {
    result_out.status = FrameStatus::InvalidImage;
    result_out.message = "unsupported image format";
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  std::string calib_msg;
  if (!validate_camera_calibration(calibration, &calib_msg)) {
    result_out.status = FrameStatus::InvalidCalibration;
    result_out.message = calib_msg;
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  if (!camera_pose_finite(camera)) {
    result_out.status = FrameStatus::InvalidCameraPose;
    result_out.message = "non-finite or degenerate camera pose";
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }
  if (camera.stamp != image_stamp) {
    result_out.status = FrameStatus::TimestampMismatch;
    result_out.message = "camera stamp must equal image stamp";
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  if (has_processed_frame_) {
    if (image_stamp == last_processed_stamp_) {
      result_out.status = FrameStatus::RepeatedFrameStamp;
      result_out.message = "repeated frame stamp";
      set_msg(message, result_out.message.c_str());
      return result_out.status;
    }
    if (image_stamp < last_processed_stamp_) {
      result_out.status = FrameStatus::OutOfOrderFrame;
      result_out.message = "out-of-order frame (no rewind)";
      set_msg(message, result_out.message.c_str());
      return result_out.status;
    }
  }

  // Detection — full image; does not mutate tracks yet.
  MarkerObservationList observations;
  const DetectStatus dst = detector_.detect(image, observations);
  if (dst != DetectStatus::Ok) {
    result_out.status = FrameStatus::DetectionFailed;
    result_out.message = (dst == DetectStatus::EmptyImage) ?
      "empty image" :
      "unsupported image format";
    set_msg(message, result_out.message.c_str());
    return result_out.status;
  }

  result_out.detections = observations;
  result_out.decoded_count = static_cast<int>(observations.size());

  // Tentative expiration at measurement time, before admitting corrections.
  // Runs on valid frames even when decoded_count == 0. Does not predict EKFs.
  // Boundary: age >= timeout removes the track first; a same-stamp observation
  // of that identity may then initialize a fresh Tentative track.
  result_out.expired_tracks = tracks_.expire_tentative_tracks(image_stamp);
  result_out.expired_tentative_count =
    static_cast<int>(result_out.expired_tracks.size());

  // Pre-scan duplicate physical identities in this frame.
  std::map<MarkerIdentity, int> id_counts;
  const int dict = config_.detector.dictionary_id;
  for (const MarkerObservation & obs : observations) {
    ++id_counts[MarkerIdentity{dict, obs.id}];
  }

  for (std::size_t i = 0; i < observations.size(); ++i) {
    const MarkerObservation & obs = observations[i];
    ObservationPipelineResult op;
    op.identity = MarkerIdentity{dict, obs.id};
    op.decoded_index = static_cast<int>(i);

    if (id_counts[op.identity] > 1) {
      op.pipeline_status = ObservationPipelineStatus::DuplicateIdentityInFrame;
      op.message = "duplicate physical identity in frame";
      ++result_out.duplicate_identity_count;
      ++result_out.rejected_observation_count;
      result_out.observations.push_back(std::move(op));
      continue;
    }

    MarkerPoseResult pose;
    const LocalizeStatus lst =
      pnp_.localize(obs, calibration, config_.marker_side_length, pose);
    op.localize_status = lst;
    if (lst != LocalizeStatus::Ok) {
      op.pipeline_status = ObservationPipelineStatus::LocalizationFailed;
      op.message = pose.message.empty() ? "localization failed" : pose.message;
      ++result_out.rejected_observation_count;
      result_out.observations.push_back(std::move(op));
      continue;
    }

    PoseCandidateSet set;
    set.identity = op.identity;
    set.stamp = image_stamp;
    set.has_camera_position = true;
    set.camera_position = camera.p_MC;

    for (std::size_t ci = 0; ci < pose.candidates.size(); ++ci) {
      const PoseCandidate & cand = pose.candidates[ci];
      if (!cand.geometrically_valid) {
        continue;
      }
      ++op.geometrically_valid_candidates;

      PnpCovarianceResult cov;
      cov_est_.estimate(
        cand, calibration, config_.marker_side_length, config_.image_noise, cov);

      MapMarkerMeasurement m;
      const MapTransformStatus mst = xform_.transform(
        obs.id, image_stamp, cand, camera,
        cov.covariance_valid ? &cov : nullptr, m);
      if (mst != MapTransformStatus::Ok || !m.pose_valid ||
        !m.covariance_valid)
      {
        // Skip unusable map candidates; do not invent covariance.
        continue;
      }
      PoseCandidateItem item;
      item.candidate_index = static_cast<int>(ci);
      item.measurement = m;
      set.candidates.push_back(item);
      ++op.map_usable_candidates;
    }

    if (set.candidates.empty()) {
      op.pipeline_status = ObservationPipelineStatus::NoUsableMapCandidates;
      op.message = "no usable map-frame candidates";
      ++result_out.rejected_observation_count;
      result_out.observations.push_back(std::move(op));
      continue;
    }

    ++result_out.geometrically_usable_count;

    std::string tr_msg;
    const ObservationProcessStatus pst =
      tracks_.process_observation(set, op.track_result, &tr_msg);
    op.message = op.track_result.message.empty() ? tr_msg : op.track_result.message;

    if (pst == ObservationProcessStatus::Initialized) {
      ++result_out.initialized_count;
      ++result_out.accepted_correction_count;
    } else if (pst == ObservationProcessStatus::Applied ||
      pst == ObservationProcessStatus::RecoveredAndApplied)
    {
      ++result_out.accepted_correction_count;
      if (op.track_result.recovered) {
        ++result_out.recovery_count;
      }
    } else if (op.track_result.observation_rejected ||
      pst == ObservationProcessStatus::AllCandidatesRejected ||
      pst == ObservationProcessStatus::DuplicateObservation)
    {
      ++result_out.rejected_observation_count;
      op.pipeline_status = ObservationPipelineStatus::TrackManagerRejected;
    } else if (pst != ObservationProcessStatus::Ok) {
      ++result_out.rejected_observation_count;
      op.pipeline_status = ObservationPipelineStatus::TrackManagerRejected;
    }

    result_out.observations.push_back(std::move(op));
  }

  has_processed_frame_ = true;
  last_processed_stamp_ = image_stamp;
  result_out.status = FrameStatus::Ok;
  result_out.message = "ok";
  set_msg(message, "ok");
  return result_out.status;
}

ProjectionStatus VmtProcessor::project_track(
  const MarkerIdentity & identity,
  const CameraPose & camera,
  const CameraCalibration & calibration,
  MarkerProjectionResult & out,
  std::string * message) const
{
  const MarkerTrack * t = tracks_.track(identity);
  if (t == nullptr || !t->ekf.initialized()) {
    out = MarkerProjectionResult{};
    out.identity = identity;
    out.status = ProjectionStatus::InvalidIdentity;
    out.message = "track not found or uninitialized";
    set_msg(message, out.message.c_str());
    return out.status;
  }
  const ProjectionStatus st = project_marker_pose(
    identity, camera.stamp, t->ekf.state().p, t->ekf.state().q, camera,
    calibration, config_.marker_side_length, out);
  set_msg(message, out.message.c_str());
  return st;
}

}  // namespace vmt
