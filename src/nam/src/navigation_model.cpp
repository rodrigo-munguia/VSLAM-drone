#include "navigation_model.hpp"

#include "navigation_process_noise.hpp"

#include <cmath>

namespace nam
{

double decay(double lambda, double dt)
{
  if (lambda == 0.0) {
    return 1.0;
  }
  return std::exp(-lambda * dt);
}

double integrated_decay(double lambda, double dt)
{
  if (lambda == 0.0) {
    return dt;
  }
  // (1 − e^{-λ dt}) / λ = −expm1(−λ dt) / λ
  return -std::expm1(-lambda * dt) / lambda;
}

bool predict_navigation_state(
  const NavigationState & prior,
  double dt,
  const MotionModelConfig & config,
  NavigationState & predicted)
{
  // Nominal map is the zero-disturbance special case of the acceleration-
  // driven transition (NAM-A2a.4a). Preserves validated A2a.2 behavior.
  return predict_navigation_state_with_acceleration(
    prior, AccelerationDisturbance::Zero(), dt, config, predicted);
}

}  // namespace nam
