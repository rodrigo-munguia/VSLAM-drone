#ifndef LOCALSLAM_ATTITUDE_MEASUREMENT_NOISE_HPP_
#define LOCALSLAM_ATTITUDE_MEASUREMENT_NOISE_HPP_

/**
 * A1c — Euler attitude measurement noise helpers.
 * R_att = diag(σ_att², σ_att², σ_att_yaw²). Quaternion updates do not use this.
 */

#include <cmath>

namespace localslam
{

/** Sentinel / invalid yaw σ → inherit effective roll/pitch σ. */
inline double resolve_sigma_att_yaw_update(double sigma_att, double sigma_att_yaw)
{
  if (!std::isfinite(sigma_att_yaw) || sigma_att_yaw < 0.0) {
    return sigma_att;
  }
  return sigma_att_yaw;
}

/** Diagonal entries of Euler attitude R (roll, pitch, yaw variances). */
inline void euler_attitude_R_variances(
  double sigma_att, double sigma_att_yaw, double & var_roll, double & var_pitch,
  double & var_yaw)
{
  const double sig_yaw = resolve_sigma_att_yaw_update(sigma_att, sigma_att_yaw);
  var_roll = sigma_att * sigma_att;
  var_pitch = var_roll;
  var_yaw = sig_yaw * sig_yaw;
}

}  // namespace localslam

#endif  // LOCALSLAM_ATTITUDE_MEASUREMENT_NOISE_HPP_