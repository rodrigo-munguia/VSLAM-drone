#include "ekf_quat_system_init.hpp"

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"
#include "weighted_linear_regression.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace localslam
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

struct Vec3Fit
{
  bool ok{false};
  arma::vec::fixed<3> intercept;
  arma::vec::fixed<3> slope;
  double residual_rms{0.0};
  double temporal_denom{0.0};

  Vec3Fit()
  {
    intercept.zeros();
    slope.zeros();
  }
};

// Independent per-axis weighted linear regression at τ=0 (NAM vec3 pattern).
Vec3Fit fit_phi_vs_tau(
  const std::vector<double> & tau,
  const std::vector<arma::vec::fixed<3>> & phis,
  const std::vector<double> & weights)
{
  Vec3Fit out;
  if (tau.size() != phis.size() || tau.size() != weights.size() || tau.size() < 2) {
    return out;
  }
  // Map τ → absolute times with t0=0 so existing helper applies.
  std::vector<double> times(tau.size());
  std::vector<double> vals(tau.size());
  double rms_acc = 0.0;
  for (int axis = 0; axis < 3; ++axis) {
    for (std::size_t i = 0; i < tau.size(); ++i) {
      times[i] = tau[i];  // t_i - t0 already; treat t0=0
      vals[i] = phis[i](axis);
    }
    const auto r = weighted_linear_regression_at_t0(times, vals, weights, 0.0);
    if (!r.ok) {
      return Vec3Fit{};
    }
    out.intercept(axis) = r.intercept;
    out.slope(axis) = r.slope;
    rms_acc += r.residual_rms * r.residual_rms;
  }
  out.residual_rms = std::sqrt(rms_acc / 3.0);
  out.ok = true;
  return out;
}

}  // namespace

bool quaternion_left_perturbation_jacobian(
  const arma::vec::fixed<4> & q_unit,
  arma::mat::fixed<4, 3> & B_out)
{
  if (!common::is_finite_vec(q_unit)) {
    return false;
  }
  arma::mat::fixed<4, 3> J_exp0;
  arma::vec::fixed<3> zero;
  zero.zeros();
  if (!common::quat_exp_map_jacobian(zero, J_exp0)) {
    return false;
  }
  // q(δθ) = Exp(δθ) ⊗ q  ⇒  B = R_mult(q) J_Exp(0)
  B_out = common::quat_right_multiply_matrix(q_unit) * J_exp0;
  return common::is_finite_mat(B_out);
}

bool construct_initial_quaternion_covariance_nav_to_body(
  const arma::vec::fixed<4> & q_unit,
  const arma::mat::fixed<3, 3> & R_theta,
  arma::mat::fixed<4, 4> & P_qq_out)
{
  arma::vec::fixed<4> qn;
  if (!common::quat_normalize(q_unit, qn)) {
    return false;
  }
  arma::mat::fixed<4, 3> B;
  if (!quaternion_left_perturbation_jacobian(qn, B)) {
    return false;
  }
  P_qq_out = B * R_theta * B.t();
  P_qq_out = 0.5 * (P_qq_out + P_qq_out.t());
  return common::is_finite_mat(P_qq_out);
}

arma::mat::fixed<3, 3> default_initial_attitude_R_theta()
{
  arma::mat::fixed<3, 3> R;
  R.zeros();
  R(0, 0) = 0.01;
  R(1, 1) = 0.01;
  R(2, 2) = 0.01;
  return R;
}

bool construct_initial_robot_covariance_quat(
  const arma::vec::fixed<4> & q_unit,
  arma::mat::fixed<13, 13> & P_out)
{
  P_out.zeros();
  arma::mat::fixed<4, 4> P_qq;
  if (!construct_initial_quaternion_covariance_nav_to_body(
        q_unit, default_initial_attitude_R_theta(), P_qq)) {
    return false;
  }
  P_out.submat(0, 0, 3, 3) = P_qq;
  // Match Euler init_euler_system_statet non-attitude diagonals:
  // ω: 0.01, p: eps, v: 0.0001
  const double eps = std::numeric_limits<double>::epsilon();
  for (int i = 4; i <= 6; ++i) {
    P_out(i, i) = 0.01;
  }
  for (int i = 7; i <= 9; ++i) {
    P_out(i, i) = eps;
  }
  for (int i = 10; i <= 12; ++i) {
    P_out(i, i) = 0.0001;
  }
  return true;
}

bool euler_rpy_to_nav_to_body_quaternion(
  double roll, double pitch, double yaw,
  arma::vec::fixed<4> & q_out)
{
  if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)) {
    return false;
  }
  double Ra2b[9];
  Euler_to_Ra2b_colum_major(roll, pitch, yaw, Ra2b);
  return common::rotation_matrix_to_quaternion(arma::mat::fixed<3, 3>(Ra2b), q_out);
}

bool nav_velocity_to_body(
  const arma::vec::fixed<4> & q_n2b,
  double v_nav_x, double v_nav_y, double v_nav_z,
  arma::vec::fixed<3> & v_body_out)
{
  arma::mat::fixed<3, 3> Rn2r;
  if (!common::rotation_matrix_body_to_nav(q_n2b, Rn2r)) {
    return false;
  }
  const arma::vec::fixed<3> v_nav({v_nav_x, v_nav_y, v_nav_z});
  v_body_out = Rn2r * v_nav;
  return v_body_out.is_finite();
}

QuatHistoricalAttitudeResult estimate_historical_attitude_quat(
  const std::vector<QuatAttitudeHistorySample> & samples,
  int64_t t0_ns,
  const QuatHistoricalAttitudeConfig & cfg,
  int64_t now_ns)
{
  QuatHistoricalAttitudeResult out;
  out.t0_ns = t0_ns;
  if (t0_ns <= 0) {
    out.reject_reason = "invalid_t0";
    return out;
  }
  if (!(cfg.window_s > 0.0) || cfg.min_samples < 2 ||
      !(cfg.min_coverage_s > 0.0) || !(cfg.max_latest_age_s >= 0.0) ||
      !(cfg.max_relative_rotation_rad > 0.0) ||
      !(cfg.max_relative_rotation_rad < kPi))
  {
    out.reject_reason = "invalid_config";
    return out;
  }

  const int64_t window_ns = static_cast<int64_t>(cfg.window_s * 1e9);
  std::vector<QuatAttitudeHistorySample> causal;
  causal.reserve(samples.size());
  for (const auto & s : samples) {
    if (s.time_ns > t0_ns || s.time_ns < t0_ns - window_ns) {
      continue;
    }
    arma::vec::fixed<4> qn;
    if (!common::quat_normalize(s.q_n2b, qn)) {
      out.reject_reason = "invalid_quaternion_sample";
      return out;
    }
    QuatAttitudeHistorySample c = s;
    c.q_n2b = qn;
    causal.push_back(c);
  }
  out.n_samples = causal.size();
  if (causal.empty()) {
    out.reject_reason = "no_causal_samples";
    return out;
  }

  // Ensure chronological order for newest selection.
  std::stable_sort(
    causal.begin(), causal.end(),
    [](const QuatAttitudeHistorySample & a, const QuatAttitudeHistorySample & b) {
      return a.time_ns < b.time_ns;
    });

  const int64_t oldest = causal.front().time_ns;
  const int64_t newest = causal.back().time_ns;
  out.coverage_s = static_cast<double>(newest - oldest) * 1e-9;
  const int64_t age_ref = (now_ns > 0) ? now_ns : t0_ns;
  out.latest_age_s = static_cast<double>(age_ref - newest) * 1e-9;
  if (out.latest_age_s < 0.0) {
    out.latest_age_s = 0.0;
  }

  auto single_fallback = [&](const char * reason) {
    out.ok = true;
    out.used_fallback_single = true;
    out.used_regression = false;
    out.q_initial = causal.back().q_n2b;
    out.omega_body.zeros();
    out.t0_ns = causal.back().time_ns;
    out.reject_reason.clear();
    out.detail = reason;
  };

  if (causal.size() < cfg.min_samples || out.coverage_s < cfg.min_coverage_s ||
      out.latest_age_s > cfg.max_latest_age_s)
  {
    if (out.latest_age_s <= cfg.max_latest_age_s) {
      single_fallback("insufficient_history_fallback_single");
      return out;
    }
    out.reject_reason = "stale_or_insufficient_history";
    return out;
  }

  const arma::vec::fixed<4> q_ref = causal.back().q_n2b;
  const double t0_s = static_cast<double>(t0_ns) * 1e-9;

  std::vector<double> tau;
  std::vector<arma::vec::fixed<3>> phis;
  std::vector<double> weights;
  tau.reserve(causal.size());
  phis.reserve(causal.size());
  weights.reserve(causal.size());

  for (const auto & s : causal) {
    arma::vec::fixed<4> q_i = common::quat_align_sign(s.q_n2b, q_ref);
    // Left relative: Exp(φ) = q_i ⊗ conj(q_ref)
    const arma::vec::fixed<4> q_rel =
      common::quat_multiply(q_i, common::quat_conjugate(q_ref));
    arma::vec::fixed<3> phi;
    if (!common::quat_log_map(q_rel, phi)) {
      out.reject_reason = "log_map_failed";
      return out;
    }
    const double mag = arma::norm(phi);
    if (!(mag <= cfg.max_relative_rotation_rad)) {
      out.reject_reason = "relative_rotation_too_large";
      return out;
    }
    const double t_s = static_cast<double>(s.time_ns) * 1e-9;
    const double tau_i = t_s - t0_s;
    const double w = exp_recency_weight(t_s, t0_s, cfg.window_s);
    if (!(w > 0.0)) {
      out.reject_reason = "bad_weight";
      return out;
    }
    tau.push_back(tau_i);
    phis.push_back(phi);
    weights.push_back(w);
  }

  const auto fit = fit_phi_vs_tau(tau, phis, weights);
  if (!fit.ok) {
    out.reject_reason = "regression_failed";
    return out;
  }
  if (!(arma::norm(fit.intercept) <= cfg.max_relative_rotation_rad)) {
    out.reject_reason = "phi0_too_large";
    return out;
  }

  arma::vec::fixed<4> dq;
  if (!common::quat_exp_map(fit.intercept, dq)) {
    out.reject_reason = "exp_map_failed";
    return out;
  }
  // q_initial = Exp(φ0) ⊗ q_ref
  arma::vec::fixed<4> q_init;
  if (!common::quat_normalize(common::quat_multiply(dq, q_ref), q_init)) {
    out.reject_reason = "normalize_failed";
    return out;
  }

  out.ok = true;
  out.used_regression = true;
  out.q_initial = q_init;
  out.phi0 = fit.intercept;
  out.slope_rad_s = fit.slope;
  // q(t+dt)=Exp(-ω dt)⊗q ⇒ with φ≈s·τ and τ=t−t0, ω = −s
  out.omega_body = -fit.slope;
  out.residual_rms_rad = fit.residual_rms;
  out.reject_reason.clear();
  out.detail = "regression";
  return out;
}

}  // namespace localslam
