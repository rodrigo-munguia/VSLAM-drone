#pragma once

#include "parameters.hpp"

#include <stdexcept>

namespace localslam
{

/**
 * Prediction models are not removed by the timing architecture work.
 *
 * Timestamp-driven production (TIME-D1) is the only execution path for
 * noise_driven (UAV). There is no wall-clock noise-driven selector.
 *
 * Other models (differential_robot, odometry_vw_robot) and unused
 * quaternion prediction remain in the tree but have not been migrated
 * onto the timestamp-driven cycle.
 */
inline bool uses_timestamp_driven_estimator(const parameters & par)
{
  return par.Prediction_model == "noise_driven";
}

inline bool uses_odometry_prediction_model(const parameters & par)
{
  return par.Prediction_model == "differential_robot" ||
         par.Prediction_model == "odometry_vw_robot";
}

/** True for every process model except noise_driven (timing not migrated). */
inline bool prediction_model_needs_timing_update(const parameters & par)
{
  return par.Prediction_model != "noise_driven";
}

inline void validate_prediction_configuration(const parameters & par)
{
  if (par.Prediction_model.empty()) {
    throw std::runtime_error("Prediction_model must not be empty.");
  }
}

}  // namespace localslam
