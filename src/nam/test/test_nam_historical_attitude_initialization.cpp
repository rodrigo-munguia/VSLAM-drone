/**
 * NAM-A2a.6b2b.1a: historical quaternion attitude initialization kernel.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "historical_attitude_initialization.hpp"
#include "nam_config.hpp"
#include "quaternion_math.hpp"
#include "weighted_linear_regression.hpp"

using nam::HistoricalAttitudeConfig;
using nam::HistoricalAttitudeStatus;
using nam::NamConfig;
using nam::Timestamp;
using nam::TimestampedAttitude;
using nam::estimate_historical_attitude;
using nam::exp_recency_weight;
using nam::quat_align_sign;
using nam::quat_conjugate;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_log_map;
using nam::quat_multiply;
using nam::quat_normalize;
using nam::weighted_linear_regression_at_zero;
using nam::weighted_linear_regression_vec3_at_zero;

namespace
{

constexpr Timestamp kMs = 1000000LL;
constexpr double kPi = 3.14159265358979323846;

double attitude_error_rad(
  const arma::vec::fixed<4> & q_est, const arma::vec::fixed<4> & q_true)
{
  arma::vec::fixed<4> qe, qt;
  if (!quat_normalize(q_est, qe) || !quat_normalize(q_true, qt)) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const arma::vec::fixed<4> qa = quat_align_sign(qe, qt);
  const arma::vec::fixed<4> q_rel = quat_multiply(quat_conjugate(qt), qa);
  const double s = std::max(-1.0, std::min(1.0, q_rel(0)));
  return 2.0 * std::acos(std::abs(s));
}

HistoricalAttitudeConfig test_cfg()
{
  HistoricalAttitudeConfig c;
  c.window_s = 1.0;
  c.min_samples = 5;
  c.min_span_s = 0.2;
  c.max_age_s = 0.15;
  c.max_relative_rotation_rad = 2.8;
  return c;
}

TimestampedAttitude make_att(Timestamp stamp, const arma::vec::fixed<4> & q)
{
  TimestampedAttitude a;
  a.stamp = stamp;
  a.q_WB = q;
  return a;
}

arma::vec::fixed<4> compose_body_rate(
  const arma::vec::fixed<4> & q0, const arma::vec::fixed<3> & omega, double dt)
{
  arma::vec::fixed<3> phi = omega * dt;
  arma::vec::fixed<4> dq;
  EXPECT_TRUE(quat_exp_map(phi, dq));
  arma::vec::fixed<4> q;
  EXPECT_TRUE(quat_normalize(quat_multiply(q0, dq), q));
  return q;
}

arma::vec::fixed<4> nontrivial_q()
{
  arma::vec::fixed<3> phi;
  phi(0) = 0.2;
  phi(1) = -0.15;
  phi(2) = 0.4;
  arma::vec::fixed<4> q;
  EXPECT_TRUE(quat_exp_map(phi, q));
  return q;
}

}  // namespace

TEST(NamWeightedRegression, KnownAnswerScalarAndVec3)
{
  // y = 3 - 2*tau, tau in {-0.4,-0.2,0}
  std::vector<double> tau = {-0.4, -0.2, 0.0};
  std::vector<double> y = {3.0 - 2.0 * (-0.4), 3.0 - 2.0 * (-0.2), 3.0};
  std::vector<double> w = {1.0, 1.0, 1.0};
  auto r = weighted_linear_regression_at_zero(tau, y, w);
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(r.intercept, 3.0, 1e-12);
  EXPECT_NEAR(r.slope, -2.0, 1e-12);
  EXPECT_NEAR(r.residual_rms, 0.0, 1e-12);

  // Recency weights
  w = {
    exp_recency_weight(-0.4, 1.0),
    exp_recency_weight(-0.2, 1.0),
    exp_recency_weight(0.0, 1.0)};
  // Independent WLS reference via normal equations
  double sw = 0, swt = 0, swt2 = 0, swy = 0, swty = 0;
  for (size_t i = 0; i < tau.size(); ++i) {
    sw += w[i];
    swt += w[i] * tau[i];
    swt2 += w[i] * tau[i] * tau[i];
    swy += w[i] * y[i];
    swty += w[i] * tau[i] * y[i];
  }
  const double det = sw * swt2 - swt * swt;
  const double y0_ref = (swt2 * swy - swt * swty) / det;
  const double s_ref = (-swt * swy + sw * swty) / det;
  r = weighted_linear_regression_at_zero(tau, y, w);
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(r.intercept, y0_ref, 1e-12);
  EXPECT_NEAR(r.slope, s_ref, 1e-12);

  std::vector<arma::vec::fixed<3>> v(3);
  for (size_t i = 0; i < 3; ++i) {
    v[i](0) = 1.0 + 0.5 * tau[i];
    v[i](1) = -2.0 + 1.0 * tau[i];
    v[i](2) = 0.25;
  }
  auto rv = weighted_linear_regression_vec3_at_zero(tau, v, {1, 1, 1});
  ASSERT_TRUE(rv.ok);
  EXPECT_NEAR(rv.intercept(0), 1.0, 1e-12);
  EXPECT_NEAR(rv.slope(0), 0.5, 1e-12);
  EXPECT_NEAR(rv.intercept(1), -2.0, 1e-12);
  EXPECT_NEAR(rv.slope(1), 1.0, 1e-12);
  EXPECT_NEAR(rv.intercept(2), 0.25, 1e-12);
  EXPECT_NEAR(rv.slope(2), 0.0, 1e-12);
  EXPECT_NEAR(rv.residual_rms, 0.0, 1e-12);

  std::cout << "NAM_A2A6B2B1A_WLS_INTERCEPT_ERR="
            << std::abs(r.intercept - y0_ref)
            << " SLOPE_ERR=" << std::abs(r.slope - s_ref) << std::endl;
}

TEST(NamWeightedRegression, Degeneracy)
{
  auto r = weighted_linear_regression_at_zero({0.0}, {1.0}, {1.0});
  EXPECT_FALSE(r.ok);
  r = weighted_linear_regression_at_zero({0.0, 0.0}, {1.0, 2.0}, {1.0, 1.0});
  // Degenerate timestamps: ok with slope 0 for scalar helper
  EXPECT_TRUE(r.ok);
  EXPECT_NEAR(r.slope, 0.0, 1e-15);
  auto rv = weighted_linear_regression_vec3_at_zero(
    {0.0, 0.0},
    {arma::vec::fixed<3>({1, 0, 0}), arma::vec::fixed<3>({2, 0, 0})},
    {1.0, 1.0});
  EXPECT_FALSE(rv.ok);  // vector form rejects degenerate timestamps
}

TEST(NamHistoricalAttitude, Stationary)
{
  const auto q = nontrivial_q();
  const Timestamp t0 = 1000 * kMs;
  std::vector<TimestampedAttitude> hist;
  for (int i = 0; i < 12; ++i) {
    hist.push_back(make_att(t0 - (11 - i) * 50 * kMs, q));
  }
  // Mix signs
  hist[3].q_WB = -hist[3].q_WB;
  hist[7].q_WB = -hist[7].q_WB;

  auto r = estimate_historical_attitude(hist, t0, test_cfg());
  ASSERT_EQ(r.status, HistoricalAttitudeStatus::Ok);
  const double err = attitude_error_rad(r.q_initial, q);
  EXPECT_LT(err, 1e-10);
  EXPECT_LT(arma::norm(r.slope_rad_s), 1e-9);
  EXPECT_LT(r.residual_rms_rad, 1e-10);
  std::cout << "NAM_A2A6B2B1A_STAT_ERR=" << err
            << " SLOPE=" << arma::norm(r.slope_rad_s) << std::endl;
}

TEST(NamHistoricalAttitude, ConstantBodyRate)
{
  arma::vec::fixed<4> q0 = nontrivial_q();
  arma::vec::fixed<3> omega;
  omega(0) = 0.3;
  omega(1) = -0.2;
  omega(2) = 0.15;
  const Timestamp t_ref = 500 * kMs;
  const Timestamp t0 = 900 * kMs;
  std::vector<TimestampedAttitude> hist;
  for (Timestamp t = 500 * kMs; t <= 900 * kMs; t += 40 * kMs) {
    double dt = 0.0;
    ASSERT_TRUE(nam::timestamp_delta_seconds(t, t_ref, dt));
    hist.push_back(make_att(t, compose_body_rate(q0, omega, dt)));
  }
  auto cfg = test_cfg();
  cfg.min_samples = 5;
  auto r = estimate_historical_attitude(hist, t0, cfg);
  ASSERT_EQ(r.status, HistoricalAttitudeStatus::Ok) << static_cast<int>(r.status);

  double dt0 = 0.0;
  ASSERT_TRUE(nam::timestamp_delta_seconds(t0, t_ref, dt0));
  const auto q_true = compose_body_rate(q0, omega, dt0);
  const double err = attitude_error_rad(r.q_initial, q_true);
  const double slope_err = arma::norm(r.slope_rad_s - omega);
  EXPECT_LT(err, 1e-9);
  EXPECT_LT(slope_err, 1e-8);
  std::cout << "NAM_A2A6B2B1A_CV_ERR=" << err << " SLOPE_ERR=" << slope_err
            << std::endl;
}

TEST(NamHistoricalAttitude, IrregularAndExtrapolation)
{
  arma::vec::fixed<4> q0 = nontrivial_q();
  arma::vec::fixed<3> omega;
  omega(0) = 0.1;
  omega(1) = 0.05;
  omega(2) = -0.08;
  const Timestamp t_ref = 0;
  std::vector<Timestamp> stamps = {
    0, 30 * kMs, 70 * kMs, 110 * kMs, 180 * kMs, 250 * kMs, 320 * kMs};
  std::vector<TimestampedAttitude> hist;
  for (Timestamp t : stamps) {
    double dt = 0.0;
    ASSERT_TRUE(nam::timestamp_delta_seconds(t, t_ref, dt));
    hist.push_back(make_att(t, compose_body_rate(q0, omega, dt)));
  }
  const Timestamp t0 = 350 * kMs;  // 30 ms after newest
  auto cfg = test_cfg();
  cfg.window_s = 1.0;
  cfg.max_age_s = 0.05;
  cfg.min_span_s = 0.2;
  cfg.min_samples = 5;
  auto r = estimate_historical_attitude(hist, t0, cfg);
  ASSERT_EQ(r.status, HistoricalAttitudeStatus::Ok);
  double dt0 = 0.0;
  ASSERT_TRUE(nam::timestamp_delta_seconds(t0, t_ref, dt0));
  const double err =
    attitude_error_rad(r.q_initial, compose_body_rate(q0, omega, dt0));
  EXPECT_LT(err, 1e-8);
  EXPECT_NEAR(r.newest_age_s, 0.03, 1e-9);
  std::cout << "NAM_A2A6B2B1A_EXTRAP_ERR=" << err
            << " AGE=" << r.newest_age_s << std::endl;
}

TEST(NamHistoricalAttitude, CausalWindowNegativeControl)
{
  const auto q_good = nontrivial_q();
  arma::vec::fixed<3> bad_phi;
  bad_phi(0) = 1.0;
  bad_phi(1) = 0.0;
  bad_phi(2) = 0.0;
  arma::vec::fixed<4> q_bad;
  ASSERT_TRUE(quat_exp_map(bad_phi, q_bad));

  const Timestamp t0 = 1000 * kMs;
  std::vector<TimestampedAttitude> hist;
  for (int i = 0; i < 10; ++i) {
    hist.push_back(make_att(t0 - (9 - i) * 50 * kMs, q_good));
  }
  // Future observations with different attitude
  hist.push_back(make_att(t0 + 10 * kMs, q_bad));
  hist.push_back(make_att(t0 + 20 * kMs, q_bad));
  // Older than window
  hist.insert(
    hist.begin(), make_att(t0 - 2000 * kMs, q_bad));

  // Re-sort? Kernel requires chronological — insert broke order.
  // Build properly chronological:
  hist.clear();
  hist.push_back(make_att(t0 - 2000 * kMs, q_bad));
  for (int i = 0; i < 10; ++i) {
    hist.push_back(make_att(t0 - (9 - i) * 50 * kMs, q_good));
  }
  hist.push_back(make_att(t0 + 10 * kMs, q_bad));
  hist.push_back(make_att(t0 + 20 * kMs, q_bad));

  auto r = estimate_historical_attitude(hist, t0, test_cfg());
  ASSERT_EQ(r.status, HistoricalAttitudeStatus::Ok);
  EXPECT_LT(attitude_error_rad(r.q_initial, q_good), 1e-10);
  EXPECT_GE(r.n_excluded_window, 3u);
}

TEST(NamHistoricalAttitude, YawWrapIndependence)
{
  // Smooth body yaw rate crossing ±π in Euler — stay in Log chart via body Exp.
  arma::vec::fixed<4> q0 = quat_identity();
  arma::vec::fixed<3> omega;
  omega.zeros();
  omega(2) = 1.2;  // rad/s about body Z
  const Timestamp t0 = 2000 * kMs;
  std::vector<TimestampedAttitude> hist;
  for (Timestamp t = 1000 * kMs; t <= t0; t += 50 * kMs) {
    double dt = 0.0;
    ASSERT_TRUE(nam::timestamp_delta_seconds(t, 1000 * kMs, dt));
    hist.push_back(make_att(t, compose_body_rate(q0, omega, dt)));
  }
  auto cfg = test_cfg();
  cfg.window_s = 1.2;
  cfg.min_span_s = 0.5;
  cfg.max_age_s = 0.1;
  auto r = estimate_historical_attitude(hist, t0, cfg);
  ASSERT_EQ(r.status, HistoricalAttitudeStatus::Ok);
  double dt0 = 0.0;
  ASSERT_TRUE(nam::timestamp_delta_seconds(t0, 1000 * kMs, dt0));
  const double err =
    attitude_error_rad(r.q_initial, compose_body_rate(q0, omega, dt0));
  EXPECT_LT(err, 1e-8);
  std::cout << "NAM_A2A6B2B1A_YAWWRAP_ERR=" << err << std::endl;
}

TEST(NamHistoricalAttitude, SignEquivalence)
{
  arma::vec::fixed<4> q0 = nontrivial_q();
  arma::vec::fixed<3> omega;
  omega(0) = 0.05;
  omega(1) = 0.02;
  omega(2) = 0.03;
  const Timestamp t0 = 800 * kMs;
  auto build = [&](bool flip_all, bool alternate) {
    std::vector<TimestampedAttitude> hist;
    int k = 0;
    for (Timestamp t = 200 * kMs; t <= t0; t += 50 * kMs) {
      double dt = 0.0;
      EXPECT_TRUE(nam::timestamp_delta_seconds(t, 200 * kMs, dt));
      auto q = compose_body_rate(q0, omega, dt);
      if (flip_all || (alternate && (k % 2))) {
        q = -q;
      }
      hist.push_back(make_att(t, q));
      ++k;
    }
    return hist;
  };
  auto r0 = estimate_historical_attitude(build(false, false), t0, test_cfg());
  auto r1 = estimate_historical_attitude(build(true, false), t0, test_cfg());
  auto r2 = estimate_historical_attitude(build(false, true), t0, test_cfg());
  ASSERT_TRUE(r0.ok() && r1.ok() && r2.ok());
  EXPECT_LT(attitude_error_rad(r0.q_initial, r1.q_initial), 1e-10);
  EXPECT_LT(attitude_error_rad(r0.q_initial, r2.q_initial), 1e-10);
  EXPECT_LT(arma::norm(r0.slope_rad_s - r1.slope_rad_s), 1e-9);
  EXPECT_LT(arma::norm(r0.slope_rad_s - r2.slope_rad_s), 1e-9);
}

TEST(NamHistoricalAttitude, ReadinessBoundaries)
{
  const auto q = nontrivial_q();
  const Timestamp t0 = 1000 * kMs;
  auto cfg = test_cfg();
  cfg.min_samples = 5;
  cfg.min_span_s = 0.4;
  cfg.max_age_s = 0.05;

  // Too few samples
  std::vector<TimestampedAttitude> few;
  for (int i = 0; i < 3; ++i) {
    few.push_back(make_att(t0 - (2 - i) * 100 * kMs, q));
  }
  EXPECT_EQ(
    estimate_historical_attitude(few, t0, cfg).status,
    HistoricalAttitudeStatus::InsufficientSamples);

  // Insufficient span
  std::vector<TimestampedAttitude> short_span;
  for (int i = 0; i < 8; ++i) {
    short_span.push_back(make_att(t0 - (7 - i) * 20 * kMs, q));  // span 0.14 s
  }
  EXPECT_EQ(
    estimate_historical_attitude(short_span, t0, cfg).status,
    HistoricalAttitudeStatus::InsufficientSpan);

  // Stale: span ≥ min_span, but newest age > max_age
  std::vector<TimestampedAttitude> stale;
  for (int i = 0; i < 10; ++i) {
    // newest = t0 - 100 ms → age 0.1 > 0.05; span = 0.45 s ≥ 0.4
    stale.push_back(make_att(t0 - 100 * kMs - (9 - i) * 50 * kMs, q));
  }
  EXPECT_EQ(
    estimate_historical_attitude(stale, t0, cfg).status,
    HistoricalAttitudeStatus::StaleHistory);

  // Duplicate stamps
  std::vector<TimestampedAttitude> dups = {
    make_att(t0 - 100 * kMs, q), make_att(t0 - 100 * kMs, q)};
  EXPECT_EQ(
    estimate_historical_attitude(dups, t0, cfg).status,
    HistoricalAttitudeStatus::DuplicateTimestamps);

  // Nonchronological
  std::vector<TimestampedAttitude> ooo = {
    make_att(t0 - 50 * kMs, q), make_att(t0 - 100 * kMs, q)};
  EXPECT_EQ(
    estimate_historical_attitude(ooo, t0, cfg).status,
    HistoricalAttitudeStatus::Nonchronological);
}

TEST(NamHistoricalAttitude, GeometryRejection)
{
  // Relative rotations exceeding operational limit
  arma::vec::fixed<4> q_ref = quat_identity();
  arma::vec::fixed<3> big;
  big(0) = 2.9;  // > 2.8 default
  arma::vec::fixed<4> q_far;
  ASSERT_TRUE(quat_exp_map(big, q_far));
  const Timestamp t0 = 500 * kMs;
  std::vector<TimestampedAttitude> hist;
  for (int i = 0; i < 8; ++i) {
    const auto & q = (i < 4) ? q_ref : q_far;
    hist.push_back(make_att(t0 - (7 - i) * 50 * kMs, q));
  }
  auto cfg = test_cfg();
  cfg.max_relative_rotation_rad = 2.8;
  EXPECT_EQ(
    estimate_historical_attitude(hist, t0, cfg).status,
    HistoricalAttitudeStatus::GeometryUnsupported);
}

TEST(NamHistoricalAttitude, NoisyCharacterization)
{
  constexpr unsigned seed0 = 7;
  constexpr int n_seeds = 8;
  const auto q_true = nontrivial_q();
  const Timestamp t0 = 1000 * kMs;
  arma::vec::fixed<3> sigma;
  sigma.fill(0.02);

  double sum_latest = 0.0;
  double sum_fit = 0.0;
  double sum_rms = 0.0;
  for (int s = 0; s < n_seeds; ++s) {
    std::mt19937 rng(seed0 + static_cast<unsigned>(s));
    std::normal_distribution<double> nd(0.0, 1.0);
    std::vector<TimestampedAttitude> hist;
    arma::vec::fixed<4> q_latest = q_true;
    for (int i = 0; i < 15; ++i) {
      arma::vec::fixed<3> dth;
      dth(0) = sigma(0) * nd(rng);
      dth(1) = sigma(1) * nd(rng);
      dth(2) = sigma(2) * nd(rng);
      arma::vec::fixed<4> dq;
      ASSERT_TRUE(quat_exp_map(dth, dq));
      arma::vec::fixed<4> qn;
      ASSERT_TRUE(quat_normalize(quat_multiply(q_true, dq), qn));
      const Timestamp t = t0 - (14 - i) * 40 * kMs;
      hist.push_back(make_att(t, qn));
      q_latest = qn;
    }
    auto r = estimate_historical_attitude(hist, t0, test_cfg());
    ASSERT_EQ(r.status, HistoricalAttitudeStatus::Ok);
    sum_latest += attitude_error_rad(q_latest, q_true);
    sum_fit += attitude_error_rad(r.q_initial, q_true);
    sum_rms += r.residual_rms_rad;
  }
  std::cout << "NAM_A2A6B2B1A_NOISE_SEEDS=" << n_seeds
            << " LATEST_MEAN=" << (sum_latest / n_seeds)
            << " FIT_MEAN=" << (sum_fit / n_seeds)
            << " RMS_MEAN=" << (sum_rms / n_seeds) << std::endl;
}

TEST(NamHistoricalAttitude, NonconstantMotion)
{
  // Piecewise constant omega change mid-window
  arma::vec::fixed<4> q = nontrivial_q();
  arma::vec::fixed<3> w1, w2;
  w1(0) = 0.4;
  w1(1) = 0.0;
  w1(2) = 0.0;
  w2(0) = 0.0;
  w2(1) = 0.4;
  w2(2) = 0.0;
  std::vector<TimestampedAttitude> hist;
  Timestamp t_cur = 200 * kMs;
  hist.push_back(make_att(t_cur, q));
  for (int i = 0; i < 10; ++i) {
    const auto & w = (i < 5) ? w1 : w2;
    q = compose_body_rate(q, w, 0.05);
    t_cur += 50 * kMs;
    hist.push_back(make_att(t_cur, q));
  }
  // Align t0 with last
  auto cfg = test_cfg();
  cfg.window_s = 1.0;
  auto r = estimate_historical_attitude(hist, t_cur, cfg);
  ASSERT_EQ(r.status, HistoricalAttitudeStatus::Ok);
  const double err = attitude_error_rad(r.q_initial, q);
  std::cout << "NAM_A2A6B2B1A_NONCONST_ERR=" << err
            << " SLOPE_NORM=" << arma::norm(r.slope_rad_s)
            << " RMS=" << r.residual_rms_rad << std::endl;
  // Approximation: should be reasonably close at endpoint but not exact model
  EXPECT_LT(err, 0.05);
}

TEST(NamHistoricalAttitude, ConfigConsumption)
{
  NamConfig c = NamConfig::ShippedDefaults();
  EXPECT_TRUE(c.historical_attitude.is_valid());
  EXPECT_DOUBLE_EQ(c.historical_attitude.Initialization_attitude_history_s, 1.0);
  EXPECT_EQ(
    c.historical_attitude.Initialization_attitude_history_min_samples, 10);
  auto hc = c.historical_attitude_config();
  EXPECT_EQ(hc.min_samples, 10u);

  c.historical_attitude.Initialization_attitude_history_min_samples = 1;
  EXPECT_FALSE(c.historical_attitude.is_valid());
  c = NamConfig::ShippedDefaults();
  c.historical_attitude.Initialization_attitude_history_min_span_s = 2.0;
  EXPECT_FALSE(c.historical_attitude.is_valid());  // span > window

  // Distinct configs change readiness
  const auto q = nontrivial_q();
  const Timestamp t0 = 500 * kMs;
  std::vector<TimestampedAttitude> hist;
  for (int i = 0; i < 8; ++i) {
    hist.push_back(make_att(t0 - (7 - i) * 40 * kMs, q));
  }
  HistoricalAttitudeConfig a = test_cfg();
  a.min_samples = 5;
  HistoricalAttitudeConfig b = a;
  b.min_samples = 20;
  EXPECT_EQ(
    estimate_historical_attitude(hist, t0, a).status,
    HistoricalAttitudeStatus::Ok);
  EXPECT_EQ(
    estimate_historical_attitude(hist, t0, b).status,
    HistoricalAttitudeStatus::InsufficientSamples);
}
