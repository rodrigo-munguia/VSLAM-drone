#ifndef NAM_NAVIGATION_MEASUREMENTS_HPP
#define NAM_NAVIGATION_MEASUREMENTS_HPP

// External navigation measurement models and EKF correction result types
// (NAM-A2a.5a/5b/5c). Position/altitude/velocity are Euclidean ENU.
// Attitude uses a 3-D relative-quaternion observation (not Euler residuals).
//
// Position / altitude R: variances [m²]. Velocity R: [m²/s²].
// Attitude angular R_theta: [rad²], right-composed local body perturbation.
//
// XY and XYZ overlap; altitude and XYZ-Z may overlap — do not fuse twice.
// World-frame velocity is optional.

#include "nam_types.hpp"

#include <armadillo>
#include <cmath>
#include <limits>

namespace nam
{

enum class MeasurementUpdateStatus
{
  Accepted,
  Gated,
  InvalidInput,
  NumericalFailure
};

// Optional NIS gate. Disabled by default. When enabled, reject if NIS >
// nis_threshold (equality is accepted). Threshold is dimensionless.
struct InnovationGatingConfig
{
  bool enabled = false;
  double nis_threshold = 0.0;

  bool is_valid() const
  {
    if (!enabled) {
      return true;
    }
    return std::isfinite(nis_threshold) && nis_threshold > 0.0;
  }
};

// Result of a measurement update attempt. Innovation / NIS are populated only
// when those quantities were successfully computed (Accepted or Gated).
struct MeasurementUpdateResult
{
  MeasurementUpdateStatus status = MeasurementUpdateStatus::InvalidInput;
  arma::vec innovation;
  double nis = std::numeric_limits<double>::quiet_NaN();

  bool accepted() const
  {
    return status == MeasurementUpdateStatus::Accepted;
  }

  bool has_innovation() const
  {
    return status == MeasurementUpdateStatus::Accepted ||
           status == MeasurementUpdateStatus::Gated;
  }

  bool has_nis() const
  {
    return has_innovation() && std::isfinite(nis);
  }
};

// Predicted horizontal position h_xy = [p_x, p_y]^T  (world ENU, m).
arma::vec::fixed<2> predicted_position_xy(const NavigationState & state);

// Predicted full position h_xyz = p_W  (world ENU, m).
arma::vec::fixed<3> predicted_position_xyz(const NavigationState & state);

// H_xy (2×13): identity selector on p_x, p_y; zeros elsewhere.
arma::mat position_xy_jacobian();

// H_xyz (3×13): identity selector on p_W; zeros elsewhere.
arma::mat position_xyz_jacobian();

// Predicted altitude h_h = p_W,z  (world ENU Z, m; positive up).
// No internal altitude-home latching or datum conversion.
double predicted_altitude(const NavigationState & state);

// H_h (1×13): unit selector on p_z; zeros elsewhere.
arma::mat altitude_jacobian();

// Predicted world-frame linear velocity h_v = v_W  (ENU, m/s).
// Independent of attitude (intentional departure from LocalSLAM body-v).
arma::vec::fixed<3> predicted_velocity_world(const NavigationState & state);

// H_v (3×13): identity selector on v_W; zeros elsewhere.
arma::mat velocity_world_jacobian();

// ---------------------------------------------------------------------------
// Quaternion attitude observation (NAM-A2a.5c)
//
// Fixed reference q_ref (typically the prior attitude). Relative quaternion:
//   q_rel = conjugate(q_ref) ⊗ q_measured_aligned
// Observation: z_theta = 2 * E * q_rel   (E selects vector part)
// Predicted:   h_theta(x; q_ref) = 2 * E * L(conjugate(q_ref)) * normalize(q_WB)
// At x = prior with q_ref = q_prior: h ≈ 0.
// For relative angle θ about unit u: innovation ≈ 2 sin(θ/2) u (≈ θ u small).
// Not a quaternion logarithm. Local approximation; large-angle limitations apply.
// Sign selection near 180° (q·q_ref ≈ 0) is ambiguous — prefer rejection.
// ---------------------------------------------------------------------------

// |q_meas · q_ref| below this (after normalize) ⇒ ambiguous sign / ~180°.
constexpr double kAttitudeSignAmbiguityTol = 1e-8;

// Vector-part selector E (3×4): [0 I3].
arma::mat::fixed<3, 4> attitude_vector_selector();

// Relative quaternion observation from aligned measured quaternion.
arma::vec::fixed<3> relative_quaternion_observation(
  const arma::vec::fixed<4> & q_ref,
  const arma::vec::fixed<4> & q_measured_aligned);

// Nonlinear predicted observation h_theta(x; q_ref). q_ref fixed.
bool predicted_attitude_observation(
  const NavigationState & state,
  const arma::vec::fixed<4> & q_ref,
  arma::vec::fixed<3> & h_out);

// Analytical H_theta (3×13) at the prior quaternion in state; q_ref fixed.
// H_q = 2 E L(conjugate(q_ref)) J_norm(q_prior); remaining blocks zero.
bool attitude_observation_jacobian(
  const NavigationState & state,
  const arma::vec::fixed<4> & q_ref,
  arma::mat & H_out);

// Noise transform T_theta = ∂z/∂δθ|_0 = s I + [r]_× for q_rel = [s, r].
// Equivalently 2 E L(q_rel) J_exp(0). When q_rel = identity, T = I.
arma::mat::fixed<3, 3> attitude_noise_transform(
  const arma::vec::fixed<4> & q_rel);

// R_obs = T R_theta Tᵀ. First-order; singular near 180° relative rotation.
bool transform_attitude_observation_covariance(
  const arma::vec::fixed<4> & q_ref,
  const arma::vec::fixed<4> & q_measured_aligned,
  const arma::mat::fixed<3, 3> & R_theta,
  arma::mat::fixed<3, 3> & R_obs_out);

// Normalize + sign-align measured quaternion to q_ref.
// Returns false on invalid / non-normalizable / ambiguous |dot| boundary.
bool prepare_aligned_attitude_measurement(
  const arma::vec::fixed<4> & q_measured,
  const arma::vec::fixed<4> & q_ref,
  arma::vec::fixed<4> & q_aligned_out);

}  // namespace nam

#endif  // NAM_NAVIGATION_MEASUREMENTS_HPP
