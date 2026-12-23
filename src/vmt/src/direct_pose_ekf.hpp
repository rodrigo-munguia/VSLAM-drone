#ifndef VMT_DIRECT_POSE_EKF_HPP
#define VMT_DIRECT_POSE_EKF_HPP

// Independent marker pose direct-state EKF (VMT-IMPL-A5a / A5b).
//
// State:  x = [px, py, pz, qw, qx, qy, qz]^T  (map ENU),  P ∈ R^{7×7}
// Predict: p⁺=p, q⁺=q, F=I₇,  Q(Δt)=Δt G(q) blockdiag(s_p I, s_θ I) Gᵀ
// Measure (A5b): projected 6-D innovation
//   L = blockdiag(I₃, 4 G_q(q_pred)ᵀ) = blockdiag(I₃, 2 E(q_pred)ᵀ)
//   ν = L (z_aligned − x),  H = L,  R₆ = L R_aligned Lᵀ
//   S = H P Hᵀ + R₆,  K = P Hᵀ S⁻¹
//   x ← x + K ν,  Joseph P, then J_N normalize
// Projected orientation residual magnitude = 2 sin(θ/2), not exactly θ.

#include "map_marker_measurement.hpp"
#include "nav_types.hpp"

#include <opencv2/core.hpp>

#include <string>

namespace vmt
{

struct ProcessNoiseConfig
{
  // Continuous-time spectral densities. Zero allowed for deterministic tests.
  double s_p = 0.0;      // position RW intensity [m²/s]
  double s_theta = 0.0;  // angular RW intensity [rad²/s]
};

// Provisional intensities for non-zero process-noise tests only (not operational
// defaults). Documented in VMT-IMPL-A5a / A5b evidence.
constexpr double kProvisionalSp_m2_per_s = 1.0e-4;
constexpr double kProvisionalStheta_rad2_per_s = 1.0e-3;

// Chi-square(6) reference thresholds (local Gaussian; not calibrated ops).
constexpr double kChi2_6_p95 = 12.592;
constexpr double kChi2_6_p99 = 16.812;
constexpr double kChi2_6_p999 = 22.458;

struct MeasurementGateConfig
{
  // If enabled and nis > nis_threshold, correct() rejects without mutation.
  // evaluate() always returns NIS regardless. Disabled by default.
  bool enable_nis_gate = false;
  double nis_threshold = kChi2_6_p99;  // provisional reference only
};

enum class EkfInitStatus
{
  Ok = 0,
  InvalidPosition,
  InvalidQuaternion,
  InvalidTimestamp,
  InvalidCovariance,
  NormalizationFailure,
};

enum class EkfPredictStatus
{
  Ok = 0,
  NotInitialized,
  InvalidTimestamp,
  BackwardTime,
  InvalidProcessNoise,
  NonFiniteResult,
  NormalizationFailure,
};

enum class EkfMeasureStatus
{
  Ok = 0,
  NotInitialized,
  InvalidMeasurement,
  InvalidCovariance,
  TimestampMismatch,
  SignAlignmentFailure,
  ProjectionFailure,
  InnovationCovarianceFailure,  // S factorization / solve failed
  NonFiniteResult,
  NormalizationFailure,
  RejectedByGate,
};

struct DirectPoseState
{
  Timestamp stamp = 0;
  Vec3d p = Vec3d(0, 0, 0);          // marker centre in map ENU
  Quatd q = quat_identity();         // scalar-first unit quaternion
  cv::Matx<double, 7, 7> P = cv::Matx<double, 7, 7>::zeros();
  bool initialized = false;
};

// Non-mutating measurement evaluation result (A5b).
struct MeasurementEvaluation
{
  EkfMeasureStatus status = EkfMeasureStatus::NotInitialized;
  std::string message;

  bool sign_flipped = false;
  cv::Vec<double, 6> innovation = cv::Vec<double, 6>::zeros();
  cv::Matx66d S = cv::Matx66d::zeros();
  cv::Matx66d R6 = cv::Matx66d::zeros();
  cv::Matx<double, 6, 7> H = cv::Matx<double, 6, 7>::zeros();

  double nis = 0.0;
  double position_error_m = 0.0;       // ||p_meas − p_pred||
  double orientation_error_rad = 0.0;  // geodesic angle (sign-aware)
  double orientation_error_deg = 0.0;
  // ||ν_q|| = ||2 Eᵀ (q_m − q_p)|| ≈ 2 sin(θ/2)
  double projected_orientation_residual = 0.0;

  double S_condition_number = 0.0;
  int S_numerical_rank = 0;
};

class DirectPoseEkf
{
public:
  explicit DirectPoseEkf(const ProcessNoiseConfig & noise = {});

  void set_process_noise(const ProcessNoiseConfig & noise);
  const ProcessNoiseConfig & process_noise() const { return noise_; }

  void set_measurement_gate(const MeasurementGateConfig & gate);
  const MeasurementGateConfig & measurement_gate() const { return gate_; }

  bool initialized() const { return state_.initialized; }
  const DirectPoseState & state() const { return state_; }

  // Replace state on success. On failure leave any previously valid state
  // unchanged. Repeated successful initialize() replaces the prior state.
  EkfInitStatus initialize(
    Timestamp stamp,
    const Vec3d & p,
    const Quatd & q,
    const cv::Matx<double, 7, 7> & P,
    std::string * message = nullptr);

  // Predict to stamp_out. Equal stamp → no-op. Backward → rejected.
  // Failed prediction does not modify state.
  EkfPredictStatus predict(Timestamp stamp_out, std::string * message = nullptr);

  // Non-mutating evaluation. Caller must predict to measurement stamp first.
  EkfMeasureStatus evaluate(
    const MapMarkerMeasurement & measurement,
    MeasurementEvaluation & out) const;

  // Evaluate then (if Ok and gate accepts) apply Joseph correction.
  // Does not advance timestamp. Failed/rejected → state unchanged.
  EkfMeasureStatus correct(
    const MapMarkerMeasurement & measurement,
    MeasurementEvaluation * evaluation_out = nullptr,
    std::string * message = nullptr);

  // --- Building blocks exposed for tests / diagnostics ---

  // Quaternion normalization Jacobian Jq = (I − q̂q̂ᵀ)/||q|| (4×4).
  static bool quat_normalize_jacobian(
    const Quatd & q_in, Quatd & q_hat_out, cv::Matx44d & Jq_out);

  // Full-state JN = blockdiag(I₃, Jq); P_n = JN P JNᵀ.
  static bool normalize_state_covariance(
    const Vec3d & p_in,
    const Quatd & q_in,
    const cv::Matx<double, 7, 7> & P_in,
    Vec3d & p_out,
    Quatd & q_out,
    cv::Matx<double, 7, 7> & P_out);

  // Right-multiplicative angular mapping G_q(q) ∈ R^{4×3}.
  static bool angular_process_jacobian(
    const Quatd & q, cv::Matx<double, 4, 3> & Gq_out);

  // E(q) = 2 G_q(q). For unit q: EᵀE = I₃, Eᵀq = 0.
  static bool angular_tangent_basis(
    const Quatd & q, cv::Matx<double, 4, 3> & E_out);

  // L = blockdiag(I₃, 2 E(q)ᵀ) = blockdiag(I₃, 4 G_q(q)ᵀ) ∈ R^{6×7}.
  static bool measurement_projection(
    const Quatd & q_pred, cv::Matx<double, 6, 7> & L_out);

  // Full G(q) ∈ R^{7×6}.
  static bool process_noise_jacobian(
    const Quatd & q, cv::Matx<double, 7, 6> & G_out);

  // Q(Δt) = Δt G blockdiag(s_p I, s_θ I) Gᵀ. Δt >= 0 required.
  static bool discrete_process_covariance(
    const Quatd & q,
    double dt_seconds,
    const ProcessNoiseConfig & noise,
    cv::Matx<double, 7, 7> & Q_out);

  // Flip quaternion sign of a state and transform P with D=blockdiag(I₃,−I₄).
  static bool flip_state_quaternion_sign(DirectPoseState & s);

  // Align measurement quaternion to predicted; transform R with D if flipped.
  static bool align_measurement_quaternion(
    const Quatd & q_pred,
    Quatd & q_meas_inout,
    cv::Matx<double, 7, 7> & R_inout,
    bool & flipped_out);

private:
  // Shared evaluation core. Writes out; does not touch state_.
  EkfMeasureStatus evaluate_impl(
    const MapMarkerMeasurement & measurement,
    MeasurementEvaluation & out) const;

  // Apply Joseph update from a successful evaluation. Commits only if valid.
  EkfMeasureStatus apply_correction(
    const MeasurementEvaluation & ev,
    std::string * message);

  ProcessNoiseConfig noise_;
  MeasurementGateConfig gate_;
  DirectPoseState state_;
};

bool validate_process_noise(
  const ProcessNoiseConfig & noise, std::string * error_message = nullptr);

}  // namespace vmt

#endif  // VMT_DIRECT_POSE_EKF_HPP
