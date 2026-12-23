#include "direct_pose_ekf.hpp"

#include "quat_math.hpp"

#include <cmath>
#include <limits>

namespace vmt
{
namespace
{

constexpr double kCovSymTol = 1e-10;
constexpr double kPsdEigTol = 1e-9;
constexpr double kSRelRankTol = 1e-12;
constexpr double kSCondReject = 1e14;

bool vec3_finite(const Vec3d & v)
{
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool mat77_finite(const cv::Matx<double, 7, 7> & S)
{
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 7; ++j) {
      if (!std::isfinite(S(i, j))) {
        return false;
      }
    }
  }
  return true;
}

bool mat66_finite(const cv::Matx66d & S)
{
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j) {
      if (!std::isfinite(S(i, j))) {
        return false;
      }
    }
  }
  return true;
}

bool mat77_symmetric(const cv::Matx<double, 7, 7> & S, double tol)
{
  for (int i = 0; i < 7; ++i) {
    for (int j = i + 1; j < 7; ++j) {
      if (std::abs(S(i, j) - S(j, i)) > tol) {
        return false;
      }
    }
  }
  return true;
}

bool mat66_symmetric(const cv::Matx66d & S, double tol)
{
  for (int i = 0; i < 6; ++i) {
    for (int j = i + 1; j < 6; ++j) {
      if (std::abs(S(i, j) - S(j, i)) > tol) {
        return false;
      }
    }
  }
  return true;
}

bool mat77_psd(const cv::Matx<double, 7, 7> & S, double eig_tol)
{
  const cv::Matx<double, 7, 7> Sym = 0.5 * (S + S.t());
  cv::Mat evals;
  cv::eigen(cv::Mat(Sym), evals);
  for (int i = 0; i < 7; ++i) {
    if (evals.at<double>(i) < -eig_tol) {
      return false;
    }
  }
  return true;
}

bool mat66_psd(const cv::Matx66d & S, double eig_tol)
{
  const cv::Matx66d Sym = 0.5 * (S + S.t());
  cv::Mat evals;
  cv::eigen(cv::Mat(Sym), evals);
  for (int i = 0; i < 6; ++i) {
    if (evals.at<double>(i) < -eig_tol) {
      return false;
    }
  }
  return true;
}

void set_msg(std::string * message, const char * text)
{
  if (message != nullptr) {
    *message = text;
  }
}

double quat_dot(const Quatd & a, const Quatd & b)
{
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
}

// Geodesic orientation angle [rad] with sign equivalence.
bool orientation_geodesic_rad(const Quatd & a, const Quatd & b, double & rad_out)
{
  Quatd aa;
  Quatd bb;
  if (!quat_normalize(a, aa) || !quat_normalize(b, bb)) {
    return false;
  }
  bb = quat_align_sign(bb, aa);
  double d = quat_dot(aa, bb);
  d = std::max(-1.0, std::min(1.0, d));
  rad_out = 2.0 * std::acos(d);
  return true;
}

// Solve S X = B with Cholesky, then LU. S is 6×6 SPD candidate.
bool solve_symmetric_6(
  const cv::Matx66d & S,
  const cv::Mat & B,
  cv::Mat & X_out)
{
  cv::Mat Smat = cv::Mat(S).clone();
  // Prefer Cholesky for SPD; fall back to LU without undocumented inflation.
  if (cv::solve(Smat, B, X_out, cv::DECOMP_CHOLESKY)) {
    return true;
  }
  return cv::solve(Smat, B, X_out, cv::DECOMP_LU);
}

void diagnose_S(
  const cv::Matx66d & S, double & cond_out, int & rank_out)
{
  cv::Mat evals;
  cv::eigen(cv::Mat(0.5 * (S + S.t())), evals);
  double smax = 0.0;
  double smin_pos = std::numeric_limits<double>::infinity();
  rank_out = 0;
  for (int i = 0; i < 6; ++i) {
    const double ev = evals.at<double>(i);
    smax = std::max(smax, std::abs(ev));
    if (ev > kSRelRankTol * std::max(smax, 1e-300)) {
      ++rank_out;
      smin_pos = std::min(smin_pos, ev);
    }
  }
  if (rank_out == 0 || !(smin_pos > 0.0) || !(smax > 0.0)) {
    cond_out = std::numeric_limits<double>::infinity();
  } else {
    cond_out = smax / smin_pos;
  }
}

bool vec6_finite(const cv::Vec<double, 6> & v)
{
  for (int i = 0; i < 6; ++i) {
    if (!std::isfinite(v(i))) {
      return false;
    }
  }
  return true;
}

}  // namespace

bool validate_process_noise(
  const ProcessNoiseConfig & noise, std::string * error_message)
{
  if (!std::isfinite(noise.s_p) || !std::isfinite(noise.s_theta)) {
    set_msg(error_message, "process noise intensities must be finite");
    return false;
  }
  if (noise.s_p < 0.0 || noise.s_theta < 0.0) {
    set_msg(error_message, "process noise intensities must be nonnegative");
    return false;
  }
  return true;
}

DirectPoseEkf::DirectPoseEkf(const ProcessNoiseConfig & noise)
: noise_(noise)
{
}

void DirectPoseEkf::set_process_noise(const ProcessNoiseConfig & noise)
{
  noise_ = noise;
}

void DirectPoseEkf::set_measurement_gate(const MeasurementGateConfig & gate)
{
  gate_ = gate;
}

bool DirectPoseEkf::quat_normalize_jacobian(
  const Quatd & q_in, Quatd & q_hat_out, cv::Matx44d & Jq_out)
{
  if (!quat_finite(q_in)) {
    return false;
  }
  const double n = std::sqrt(
    q_in[0] * q_in[0] + q_in[1] * q_in[1] + q_in[2] * q_in[2] +
    q_in[3] * q_in[3]);
  if (!(n > kQuatNormEps)) {
    return false;
  }
  if (!quat_normalize(q_in, q_hat_out)) {
    return false;
  }
  Jq_out = cv::Matx44d::eye() * (1.0 / n);
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      Jq_out(i, j) -= (q_hat_out[i] * q_hat_out[j]) / n;
    }
  }
  return true;
}

bool DirectPoseEkf::normalize_state_covariance(
  const Vec3d & p_in,
  const Quatd & q_in,
  const cv::Matx<double, 7, 7> & P_in,
  Vec3d & p_out,
  Quatd & q_out,
  cv::Matx<double, 7, 7> & P_out)
{
  if (!vec3_finite(p_in) || !mat77_finite(P_in)) {
    return false;
  }
  Quatd q_hat;
  cv::Matx44d Jq;
  if (!quat_normalize_jacobian(q_in, q_hat, Jq)) {
    return false;
  }

  cv::Matx<double, 7, 7> JN = cv::Matx<double, 7, 7>::zeros();
  for (int i = 0; i < 3; ++i) {
    JN(i, i) = 1.0;
  }
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      JN(3 + i, 3 + j) = Jq(i, j);
    }
  }

  P_out = JN * P_in * JN.t();
  P_out = 0.5 * (P_out + P_out.t());
  if (!mat77_finite(P_out)) {
    return false;
  }

  p_out = p_in;
  q_out = q_hat;
  return true;
}

bool DirectPoseEkf::angular_process_jacobian(
  const Quatd & q, cv::Matx<double, 4, 3> & Gq_out)
{
  Quatd u;
  if (!quat_normalize(q, u)) {
    return false;
  }
  const double qw = u[0];
  const double qx = u[1];
  const double qy = u[2];
  const double qz = u[3];
  Gq_out = cv::Matx<double, 4, 3>(
    -0.5 * qx, -0.5 * qy, -0.5 * qz,
    0.5 * qw, -0.5 * qz, 0.5 * qy,
    0.5 * qz, 0.5 * qw, -0.5 * qx,
    -0.5 * qy, 0.5 * qx, 0.5 * qw);
  return true;
}

bool DirectPoseEkf::angular_tangent_basis(
  const Quatd & q, cv::Matx<double, 4, 3> & E_out)
{
  cv::Matx<double, 4, 3> Gq;
  if (!angular_process_jacobian(q, Gq)) {
    return false;
  }
  E_out = 2.0 * Gq;
  return true;
}

bool DirectPoseEkf::measurement_projection(
  const Quatd & q_pred, cv::Matx<double, 6, 7> & L_out)
{
  cv::Matx<double, 4, 3> E;
  if (!angular_tangent_basis(q_pred, E)) {
    return false;
  }
  // L = blockdiag(I₃, 2 Eᵀ)
  L_out = cv::Matx<double, 6, 7>::zeros();
  for (int i = 0; i < 3; ++i) {
    L_out(i, i) = 1.0;
  }
  const cv::Matx<double, 3, 4> Et2 = 2.0 * E.t();
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 4; ++j) {
      L_out(3 + i, 3 + j) = Et2(i, j);
    }
  }
  return true;
}

bool DirectPoseEkf::process_noise_jacobian(
  const Quatd & q, cv::Matx<double, 7, 6> & G_out)
{
  cv::Matx<double, 4, 3> Gq;
  if (!angular_process_jacobian(q, Gq)) {
    return false;
  }
  G_out = cv::Matx<double, 7, 6>::zeros();
  for (int i = 0; i < 3; ++i) {
    G_out(i, i) = 1.0;
  }
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 3; ++j) {
      G_out(3 + i, 3 + j) = Gq(i, j);
    }
  }
  return true;
}

bool DirectPoseEkf::discrete_process_covariance(
  const Quatd & q,
  double dt_seconds,
  const ProcessNoiseConfig & noise,
  cv::Matx<double, 7, 7> & Q_out)
{
  if (!std::isfinite(dt_seconds) || dt_seconds < 0.0) {
    return false;
  }
  if (!validate_process_noise(noise)) {
    return false;
  }
  if (dt_seconds == 0.0 || (noise.s_p == 0.0 && noise.s_theta == 0.0)) {
    Q_out = cv::Matx<double, 7, 7>::zeros();
    return true;
  }

  cv::Matx<double, 7, 6> G;
  if (!process_noise_jacobian(q, G)) {
    return false;
  }

  cv::Matx66d S = cv::Matx66d::zeros();
  for (int i = 0; i < 3; ++i) {
    S(i, i) = noise.s_p;
    S(3 + i, 3 + i) = noise.s_theta;
  }

  Q_out = dt_seconds * (G * S * G.t());
  Q_out = 0.5 * (Q_out + Q_out.t());
  return mat77_finite(Q_out);
}

bool DirectPoseEkf::flip_state_quaternion_sign(DirectPoseState & s)
{
  if (!s.initialized) {
    return false;
  }
  s.q = Quatd(-s.q[0], -s.q[1], -s.q[2], -s.q[3]);
  cv::Matx<double, 7, 7> P = s.P;
  for (int i = 0; i < 3; ++i) {
    for (int j = 3; j < 7; ++j) {
      P(i, j) = -P(i, j);
      P(j, i) = -P(j, i);
    }
  }
  s.P = P;
  return true;
}

bool DirectPoseEkf::align_measurement_quaternion(
  const Quatd & q_pred,
  Quatd & q_meas_inout,
  cv::Matx<double, 7, 7> & R_inout,
  bool & flipped_out)
{
  Quatd q_p;
  Quatd q_m;
  if (!quat_normalize(q_pred, q_p) || !quat_normalize(q_meas_inout, q_m)) {
    return false;
  }
  flipped_out = false;
  if (quat_dot(q_m, q_p) < 0.0) {
    q_m = Quatd(-q_m[0], -q_m[1], -q_m[2], -q_m[3]);
    for (int i = 0; i < 3; ++i) {
      for (int j = 3; j < 7; ++j) {
        R_inout(i, j) = -R_inout(i, j);
        R_inout(j, i) = -R_inout(j, i);
      }
    }
    flipped_out = true;
  }
  q_meas_inout = q_m;
  return true;
}

EkfInitStatus DirectPoseEkf::initialize(
  Timestamp stamp,
  const Vec3d & p,
  const Quatd & q,
  const cv::Matx<double, 7, 7> & P,
  std::string * message)
{
  if (!timestamp_in_domain(stamp)) {
    set_msg(message, "timestamp out of domain");
    return EkfInitStatus::InvalidTimestamp;
  }
  if (!vec3_finite(p)) {
    set_msg(message, "position nonfinite");
    return EkfInitStatus::InvalidPosition;
  }
  if (!quat_finite(q)) {
    set_msg(message, "quaternion nonfinite");
    return EkfInitStatus::InvalidQuaternion;
  }
  const double n2 =
    q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
  if (!(n2 > kQuatNormEps * kQuatNormEps)) {
    set_msg(message, "quaternion degenerate");
    return EkfInitStatus::InvalidQuaternion;
  }
  if (!mat77_finite(P)) {
    set_msg(message, "covariance nonfinite");
    return EkfInitStatus::InvalidCovariance;
  }
  if (!mat77_symmetric(P, kCovSymTol)) {
    set_msg(message, "covariance not symmetric");
    return EkfInitStatus::InvalidCovariance;
  }
  if (!mat77_psd(P, kPsdEigTol)) {
    set_msg(message, "covariance not PSD within tolerance");
    return EkfInitStatus::InvalidCovariance;
  }

  Vec3d p_n;
  Quatd q_n;
  cv::Matx<double, 7, 7> P_n;
  if (!normalize_state_covariance(p, q, P, p_n, q_n, P_n)) {
    set_msg(message, "state normalization failed");
    return EkfInitStatus::NormalizationFailure;
  }
  if (!mat77_psd(P_n, kPsdEigTol)) {
    set_msg(message, "normalized covariance not PSD");
    return EkfInitStatus::InvalidCovariance;
  }

  state_.stamp = stamp;
  state_.p = p_n;
  state_.q = q_n;
  state_.P = P_n;
  state_.initialized = true;
  set_msg(message, "ok");
  return EkfInitStatus::Ok;
}

EkfPredictStatus DirectPoseEkf::predict(
  Timestamp stamp_out, std::string * message)
{
  if (!state_.initialized) {
    set_msg(message, "estimator not initialized");
    return EkfPredictStatus::NotInitialized;
  }
  if (!timestamp_in_domain(stamp_out) || !timestamp_in_domain(state_.stamp)) {
    set_msg(message, "timestamp out of domain");
    return EkfPredictStatus::InvalidTimestamp;
  }
  if (stamp_out < state_.stamp) {
    set_msg(message, "backward prediction rejected");
    return EkfPredictStatus::BackwardTime;
  }
  if (stamp_out == state_.stamp) {
    set_msg(message, "equal timestamp no-op");
    return EkfPredictStatus::Ok;
  }

  std::string noise_err;
  if (!validate_process_noise(noise_, &noise_err)) {
    set_msg(message, noise_err.c_str());
    return EkfPredictStatus::InvalidProcessNoise;
  }

  double dt = 0.0;
  if (!timestamp_delta_seconds(stamp_out, state_.stamp, dt)) {
    set_msg(message, "failed to compute prediction interval");
    return EkfPredictStatus::InvalidTimestamp;
  }

  cv::Matx<double, 7, 7> Q;
  if (!discrete_process_covariance(state_.q, dt, noise_, Q)) {
    set_msg(message, "process covariance construction failed");
    return EkfPredictStatus::NonFiniteResult;
  }
  if (!mat77_symmetric(Q, kCovSymTol) || !mat77_psd(Q, kPsdEigTol)) {
    set_msg(message, "process covariance not PSD/symmetric");
    return EkfPredictStatus::NonFiniteResult;
  }

  cv::Matx<double, 7, 7> P_next = state_.P + Q;
  P_next = 0.5 * (P_next + P_next.t());
  if (!mat77_finite(P_next)) {
    set_msg(message, "predicted covariance nonfinite");
    return EkfPredictStatus::NonFiniteResult;
  }

  Vec3d p_n;
  Quatd q_n;
  cv::Matx<double, 7, 7> P_n;
  if (!normalize_state_covariance(state_.p, state_.q, P_next, p_n, q_n, P_n)) {
    set_msg(message, "prediction normalization failed");
    return EkfPredictStatus::NormalizationFailure;
  }
  if (!mat77_psd(P_n, kPsdEigTol)) {
    set_msg(message, "predicted normalized covariance not PSD");
    return EkfPredictStatus::NonFiniteResult;
  }

  state_.stamp = stamp_out;
  state_.p = p_n;
  state_.q = q_n;
  state_.P = P_n;
  set_msg(message, "ok");
  return EkfPredictStatus::Ok;
}

EkfMeasureStatus DirectPoseEkf::evaluate_impl(
  const MapMarkerMeasurement & measurement,
  MeasurementEvaluation & out) const
{
  out = MeasurementEvaluation{};

  if (!state_.initialized) {
    out.status = EkfMeasureStatus::NotInitialized;
    out.message = "estimator not initialized";
    return out.status;
  }
  if (!measurement.pose_valid) {
    out.status = EkfMeasureStatus::InvalidMeasurement;
    out.message = "measurement pose invalid";
    return out.status;
  }
  if (!measurement.covariance_valid) {
    out.status = EkfMeasureStatus::InvalidCovariance;
    out.message = "measurement covariance invalid";
    return out.status;
  }
  if (measurement.stamp != state_.stamp) {
    out.status = EkfMeasureStatus::TimestampMismatch;
    out.message = "measurement stamp does not match predicted state stamp";
    return out.status;
  }
  if (!vec3_finite(measurement.p_MA) || !quat_finite(measurement.q_MA)) {
    out.status = EkfMeasureStatus::InvalidMeasurement;
    out.message = "measurement pose nonfinite";
    return out.status;
  }
  if (!quat_is_unit(measurement.q_MA)) {
    out.status = EkfMeasureStatus::InvalidMeasurement;
    out.message = "measurement quaternion not unit";
    return out.status;
  }
  if (!mat77_finite(measurement.covariance) ||
    !mat77_symmetric(measurement.covariance, kCovSymTol) ||
    !mat77_psd(measurement.covariance, kPsdEigTol))
  {
    out.status = EkfMeasureStatus::InvalidCovariance;
    out.message = "measurement covariance not finite/symmetric/PSD";
    return out.status;
  }

  Quatd q_m = measurement.q_MA;
  cv::Matx<double, 7, 7> R = measurement.covariance;
  bool flipped = false;
  if (!align_measurement_quaternion(state_.q, q_m, R, flipped)) {
    out.status = EkfMeasureStatus::SignAlignmentFailure;
    out.message = "quaternion sign alignment failed";
    return out.status;
  }
  out.sign_flipped = flipped;

  cv::Matx<double, 6, 7> L;
  if (!measurement_projection(state_.q, L)) {
    out.status = EkfMeasureStatus::ProjectionFailure;
    out.message = "measurement projection failed";
    return out.status;
  }
  out.H = L;

  cv::Vec<double, 7> dz;
  dz(0) = measurement.p_MA[0] - state_.p[0];
  dz(1) = measurement.p_MA[1] - state_.p[1];
  dz(2) = measurement.p_MA[2] - state_.p[2];
  dz(3) = q_m[0] - state_.q[0];
  dz(4) = q_m[1] - state_.q[1];
  dz(5) = q_m[2] - state_.q[2];
  dz(6) = q_m[3] - state_.q[3];

  const cv::Vec<double, 6> innov = L * dz;
  if (!vec6_finite(innov)) {
    out.status = EkfMeasureStatus::NonFiniteResult;
    out.message = "innovation nonfinite";
    return out.status;
  }
  out.innovation = innov;

  cv::Matx66d R6 = L * R * L.t();
  R6 = 0.5 * (R6 + R6.t());
  if (!mat66_finite(R6) || !mat66_symmetric(R6, kCovSymTol) ||
    !mat66_psd(R6, kPsdEigTol))
  {
    out.status = EkfMeasureStatus::InvalidCovariance;
    out.message = "projected R6 invalid";
    return out.status;
  }
  out.R6 = R6;

  cv::Matx66d S = L * state_.P * L.t() + R6;
  S = 0.5 * (S + S.t());
  if (!mat66_finite(S) || !mat66_symmetric(S, kCovSymTol)) {
    out.status = EkfMeasureStatus::InnovationCovarianceFailure;
    out.message = "innovation covariance S nonfinite/asymmetric";
    return out.status;
  }
  diagnose_S(S, out.S_condition_number, out.S_numerical_rank);
  if (out.S_numerical_rank < 6 ||
    !(out.S_condition_number < kSCondReject) ||
    !mat66_psd(S, kPsdEigTol))
  {
    out.status = EkfMeasureStatus::InnovationCovarianceFailure;
    out.message = "innovation covariance S numerically unsuitable";
    return out.status;
  }
  out.S = S;

  cv::Mat innov_mat(6, 1, CV_64F);
  for (int i = 0; i < 6; ++i) {
    innov_mat.at<double>(i, 0) = innov(i);
  }
  cv::Mat w;
  if (!solve_symmetric_6(S, innov_mat, w)) {
    out.status = EkfMeasureStatus::InnovationCovarianceFailure;
    out.message = "failed to factor/solve innovation covariance S";
    return out.status;
  }
  double nis = 0.0;
  for (int i = 0; i < 6; ++i) {
    nis += innov(i) * w.at<double>(i, 0);
  }
  if (!std::isfinite(nis) || nis < -1e-9) {
    out.status = EkfMeasureStatus::InnovationCovarianceFailure;
    out.message = "NIS nonfinite or negative";
    return out.status;
  }
  out.nis = std::max(0.0, nis);

  out.position_error_m = cv::norm(measurement.p_MA - state_.p);
  if (!orientation_geodesic_rad(
      state_.q, q_m, out.orientation_error_rad))
  {
    out.status = EkfMeasureStatus::NonFiniteResult;
    out.message = "orientation discrepancy failed";
    return out.status;
  }
  out.orientation_error_deg = out.orientation_error_rad * 180.0 / CV_PI;
  out.projected_orientation_residual = std::sqrt(
    innov(3) * innov(3) + innov(4) * innov(4) + innov(5) * innov(5));

  out.status = EkfMeasureStatus::Ok;
  out.message = "ok";
  return out.status;
}

EkfMeasureStatus DirectPoseEkf::evaluate(
  const MapMarkerMeasurement & measurement,
  MeasurementEvaluation & out) const
{
  return evaluate_impl(measurement, out);
}

EkfMeasureStatus DirectPoseEkf::apply_correction(
  const MeasurementEvaluation & ev,
  std::string * message)
{
  // K = P Hᵀ S⁻¹  ⇒  solve S Kᵀ = H Pᵀ
  cv::Mat PHt = cv::Mat(state_.P * ev.H.t());  // 7×6
  cv::Mat Kt;
  if (!solve_symmetric_6(ev.S, PHt.t(), Kt)) {
    set_msg(message, "Kalman gain solve failed");
    return EkfMeasureStatus::InnovationCovarianceFailure;
  }
  cv::Matx<double, 7, 6> K;
  for (int i = 0; i < 7; ++i) {
    for (int j = 0; j < 6; ++j) {
      K(i, j) = Kt.at<double>(j, i);
      if (!std::isfinite(K(i, j))) {
        set_msg(message, "Kalman gain nonfinite");
        return EkfMeasureStatus::NonFiniteResult;
      }
    }
  }

  cv::Vec<double, 7> x;
  x(0) = state_.p[0];
  x(1) = state_.p[1];
  x(2) = state_.p[2];
  x(3) = state_.q[0];
  x(4) = state_.q[1];
  x(5) = state_.q[2];
  x(6) = state_.q[3];

  const cv::Vec<double, 7> dx = K * ev.innovation;
  const cv::Vec<double, 7> x_corr = x + dx;
  for (int i = 0; i < 7; ++i) {
    if (!std::isfinite(x_corr(i))) {
      set_msg(message, "corrected state nonfinite");
      return EkfMeasureStatus::NonFiniteResult;
    }
  }

  // Joseph: P = (I − K H) P (I − K H)ᵀ + K R6 Kᵀ
  const cv::Matx<double, 7, 7> IKH =
    cv::Matx<double, 7, 7>::eye() - K * ev.H;
  cv::Matx<double, 7, 7> P_corr =
    IKH * state_.P * IKH.t() + K * ev.R6 * K.t();
  P_corr = 0.5 * (P_corr + P_corr.t());
  if (!mat77_finite(P_corr)) {
    set_msg(message, "Joseph covariance nonfinite");
    return EkfMeasureStatus::NonFiniteResult;
  }

  const Vec3d p_raw(x_corr(0), x_corr(1), x_corr(2));
  const Quatd q_raw(x_corr(3), x_corr(4), x_corr(5), x_corr(6));
  Vec3d p_n;
  Quatd q_n;
  cv::Matx<double, 7, 7> P_n;
  if (!normalize_state_covariance(p_raw, q_raw, P_corr, p_n, q_n, P_n)) {
    set_msg(message, "post-update normalization failed");
    return EkfMeasureStatus::NormalizationFailure;
  }
  if (!mat77_symmetric(P_n, kCovSymTol) || !mat77_psd(P_n, kPsdEigTol)) {
    set_msg(message, "normalized corrected covariance invalid");
    return EkfMeasureStatus::NonFiniteResult;
  }
  if (!quat_is_unit(q_n) || !vec3_finite(p_n)) {
    set_msg(message, "normalized corrected pose invalid");
    return EkfMeasureStatus::NonFiniteResult;
  }

  // Commit (timestamp unchanged).
  state_.p = p_n;
  state_.q = q_n;
  state_.P = P_n;
  set_msg(message, "ok");
  return EkfMeasureStatus::Ok;
}

EkfMeasureStatus DirectPoseEkf::correct(
  const MapMarkerMeasurement & measurement,
  MeasurementEvaluation * evaluation_out,
  std::string * message)
{
  MeasurementEvaluation ev;
  const EkfMeasureStatus st = evaluate_impl(measurement, ev);
  if (evaluation_out != nullptr) {
    *evaluation_out = ev;
  }
  if (st != EkfMeasureStatus::Ok) {
    set_msg(message, ev.message.c_str());
    return st;
  }

  if (gate_.enable_nis_gate) {
    if (!std::isfinite(gate_.nis_threshold) || gate_.nis_threshold < 0.0) {
      set_msg(message, "invalid NIS gate threshold");
      return EkfMeasureStatus::InvalidMeasurement;
    }
    if (ev.nis > gate_.nis_threshold) {
      if (evaluation_out != nullptr) {
        evaluation_out->status = EkfMeasureStatus::RejectedByGate;
        evaluation_out->message = "rejected by NIS gate";
      }
      set_msg(message, "rejected by NIS gate");
      return EkfMeasureStatus::RejectedByGate;
    }
  }

  return apply_correction(ev, message);
}

}  // namespace vmt
