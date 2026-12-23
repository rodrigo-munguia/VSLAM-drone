#ifndef NAM_VISUAL_FRAME_CORRECTION_HPP
#define NAM_VISUAL_FRAME_CORRECTION_HPP

// Joint VisualFrame correction at a fixed camera epoch (NAM-A3.8).
// One common prior; one joint S/K/update. Sequential single-landmark API
// remains on NavigationFilter for diagnostics.

#include "camera_model.hpp"
#include "visual_frame_observations.hpp"

namespace nam
{

class NavigationFilter;

// Admit eligible observations: drop non-Eligible, enforce unique LandmarkId
// (first wins), require landmark present in filter, require finite pixels in
// image domain [0, W-1]×[0, H-1] when camera_model is provided (matches
// NavigationFilter::update_landmark_observation). Mutates `frame` in place.
void admit_visual_frame_observations(
  VisualFrameObservations & frame,
  const NavigationFilter & filter,
  const CameraModelConfig * camera_model = nullptr);

// Admit → assemble joint measurement at the current prior → one joint update.
// Caller must already have predicted authoritatively to frame.acquisition_stamp
// when corrections are intended. No intermediate predictions.
VisualFrameCorrectionResult apply_visual_frame_corrections(
  NavigationFilter & filter,
  VisualFrameObservations & frame,
  const CameraModelConfig & camera_model);

}  // namespace nam

#endif  // NAM_VISUAL_FRAME_CORRECTION_HPP
