#include "visual/mapped_projection.hpp"

#include <cmath>

namespace nam
{
namespace visual
{

const char * to_string(MappedVisibility v)
{
  switch (v) {
    case MappedVisibility::ValidInsideImage: return "ValidInsideImage";
    case MappedVisibility::ValidOutsideImage: return "ValidOutsideImage";
    case MappedVisibility::BehindCamera: return "BehindCamera";
    case MappedVisibility::NearZeroDepth: return "NearZeroDepth";
    case MappedVisibility::InvalidGeometry: return "InvalidGeometry";
    case MappedVisibility::InvalidDistortionDomain:
      return "InvalidDistortionDomain";
    case MappedVisibility::Nonfinite: return "Nonfinite";
    case MappedVisibility::Unreliable: return "Unreliable";
  }
  return "Unknown";
}

const char * to_string(ProjectionReliability r)
{
  switch (r) {
    case ProjectionReliability::Reliable: return "Reliable";
    case ProjectionReliability::UnreliableHeuristic:
      return "UnreliableHeuristic";
    case ProjectionReliability::Unavailable: return "Unavailable";
  }
  return "Unknown";
}

namespace
{

MappedVisibility from_projection_status(ProjectionStatus s)
{
  switch (s) {
    case ProjectionStatus::ValidInsideImage:
      return MappedVisibility::ValidInsideImage;
    case ProjectionStatus::ValidOutsideImage:
      return MappedVisibility::ValidOutsideImage;
    case ProjectionStatus::InvalidDepth:
      return MappedVisibility::BehindCamera;
    case ProjectionStatus::OutsideValidDomain:
      return MappedVisibility::InvalidDistortionDomain;
    case ProjectionStatus::InvalidCameraModel:
    case ProjectionStatus::InvalidInput:
      return MappedVisibility::InvalidGeometry;
  }
  return MappedVisibility::InvalidGeometry;
}

}  // namespace

MappedProjectionBatch project_mapped_landmarks(
  const CameraPriorResult & prior,
  const CameraModelConfig & model,
  const std::vector<LandmarkId> & landmark_ids,
  const std::vector<arma::vec::fixed<3>> & landmark_means,
  const CandidateTrackRegistry * registry,
  const MapExclusionPolicy & policy)
{
  MappedProjectionBatch out;
  if (!prior.ok() || landmark_ids.size() != landmark_means.size()) {
    return out;
  }
  out.projections.reserve(landmark_ids.size());

  for (std::size_t i = 0; i < landmark_ids.size(); ++i) {
    MappedLandmarkProjection mp;
    mp.landmark_id = landmark_ids[i];
    if (registry != nullptr) {
      if (const MappedTrack * mt =
            registry->find_mapped_by_landmark(landmark_ids[i]))
      {
        mp.track_id = mt->id;
      }
    }

    const arma::vec::fixed<3> & m = landmark_means[i];
    if (!is_finite_vec(m)) {
      mp.visibility = MappedVisibility::Nonfinite;
      mp.reliability = ProjectionReliability::Unavailable;
      ++out.invalid;
      out.projections.push_back(mp);
      continue;
    }

    LandmarkProjection proj;
    if (!project_landmark(prior.nav, m, model, proj)) {
      // Keep the cause: behind-camera and outside-domain points are ordinary
      // out-of-view landmarks, not invalid geometry (NAM-A5 map management).
      mp.geometric_status = proj.status;
      mp.visibility = from_projection_status(proj.status);
      mp.reliability = ProjectionReliability::Unavailable;
      ++out.invalid;
      out.projections.push_back(mp);
      continue;
    }

    mp.geometric_status = proj.status;
    mp.u = proj.pixel(0);
    mp.v = proj.pixel(1);
    mp.depth_m = proj.m_C(2);
    mp.visibility = from_projection_status(proj.status);

    if (proj.status == ProjectionStatus::InvalidDepth &&
        std::isfinite(mp.depth_m) && mp.depth_m >= 0.0 &&
        mp.depth_m < model.min_depth_m)
    {
      mp.visibility = MappedVisibility::NearZeroDepth;
    }

    if (mp.visibility == MappedVisibility::ValidInsideImage) {
      ++out.valid_inside;
      ++out.expected_visible;
      if (policy.require_inside_image) {
        mp.reliability = ProjectionReliability::Reliable;
      }
    } else if (mp.visibility == MappedVisibility::ValidOutsideImage) {
      mp.reliability = ProjectionReliability::UnreliableHeuristic;
      ++out.unreliable;
    } else {
      mp.reliability = ProjectionReliability::Unavailable;
      ++out.invalid;
    }

    // Heuristic reliability only — no P_zz gate in A3.4b (documented).
    out.projections.push_back(mp);
  }
  return out;
}

ExclusionMask build_mapped_exclusion_mask(
  const CameraFrame & frame,
  const MappedProjectionBatch & projections,
  const CandidateTrackRegistry & registry,
  int radius_px)
{
  ExclusionMask excl;
  excl.acquisition_stamp = frame.acquisition_stamp;
  excl.calibration_generation = frame.calibration_generation;
  excl.optical_frame = frame.optical_frame;
  excl.present = true;

  std::vector<cv::Point2f> centers;
  centers.reserve(projections.projections.size());

  for (const auto & p : projections.projections) {
    if (p.visibility != MappedVisibility::ValidInsideImage) {
      continue;
    }
    if (p.reliability != ProjectionReliability::Reliable) {
      continue;
    }

    bool use_observed = false;
    double ou = p.u;
    double ov = p.v;

    if (p.track_id.has_value()) {
      if (const MappedTrack * mt = registry.find_mapped(*p.track_id)) {
        if (mt->state == MappedTrackState::ActiveMapped &&
            mt->latest_stamp == frame.acquisition_stamp &&
            std::isfinite(mt->u) && std::isfinite(mt->v))
        {
          // Prefer current accepted observation when available at this epoch.
          ou = mt->u;
          ov = mt->v;
          use_observed = true;
        } else if (mt->state == MappedTrackState::LostMapped) {
          // Lost but reliably expected-visible → predicted pixel.
          use_observed = false;
        }
      }
    }
    (void)use_observed;
    centers.emplace_back(static_cast<float>(ou), static_cast<float>(ov));
  }

  excl.mask = make_point_exclusion_mask(
    frame.gray.cols, frame.gray.rows, centers, radius_px);
  return excl;
}

}  // namespace visual
}  // namespace nam
