#include "visual_frame_correction.hpp"

#include "joint_visual_correction.hpp"
#include "navigation_filter.hpp"
#include "visual_correction.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace nam
{
namespace
{

bool finite_pixel(double u, double v)
{
  return std::isfinite(u) && std::isfinite(v);
}

bool pixel_in_image_domain(
  double u, double v, const CameraModelConfig * camera_model)
{
  if (!finite_pixel(u, v) || u < 0.0 || v < 0.0) {
    return false;
  }
  if (camera_model == nullptr) {
    return true;  // lower-bound only; full bounds at EKF update
  }
  const auto & K = camera_model->intrinsics;
  if (K.width <= 0 || K.height <= 0) {
    return false;
  }
  return u <= static_cast<double>(K.width - 1) &&
         v <= static_cast<double>(K.height - 1);
}

}  // namespace

void admit_visual_frame_observations(
  VisualFrameObservations & frame,
  const NavigationFilter & filter,
  const CameraModelConfig * camera_model)
{
  std::unordered_set<LandmarkId> seen;
  std::uint64_t rejected = 0;
  std::vector<VisualObservation> kept;
  kept.reserve(frame.observations.size());

  for (auto & obs : frame.observations) {
    if (obs.eligibility != VisualObservationEligibility::Eligible) {
      ++rejected;
      continue;
    }
    if (!pixel_in_image_domain(obs.u, obs.v, camera_model)) {
      obs.eligibility = VisualObservationEligibility::RejectedInvalidPixel;
      ++rejected;
      continue;
    }
    if (obs.landmark_id == 0) {
      obs.eligibility = VisualObservationEligibility::RejectedUnknownLandmark;
      ++rejected;
      continue;
    }
    if (!filter.landmark_position(obs.landmark_id).has_value()) {
      obs.eligibility = VisualObservationEligibility::RejectedRemovedLandmark;
      ++rejected;
      continue;
    }
    if (!seen.insert(obs.landmark_id).second) {
      obs.eligibility = VisualObservationEligibility::RejectedDuplicateLandmark;
      ++rejected;
      continue;
    }
    kept.push_back(obs);
  }

  frame.observations = std::move(kept);
  frame.rejected_count += rejected;
  std::sort(
    frame.observations.begin(), frame.observations.end(),
    [](const VisualObservation & a, const VisualObservation & b) {
      return a.landmark_id < b.landmark_id;
    });
}

VisualFrameCorrectionResult apply_visual_frame_corrections(
  NavigationFilter & filter,
  VisualFrameObservations & frame,
  const CameraModelConfig & camera_model)
{
  // NAM-A3.8: joint visual correction is the production VisualFrame path.
  return apply_visual_frame_corrections_joint(filter, frame, camera_model);
}

}  // namespace nam
