/**
 * VSLAM-LS-INIT-A2: weighted regression + historical orientation + buffer.
 */

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "attitude_history_buffer.hpp"
#include "historical_orientation.hpp"
#include "weighted_linear_regression.hpp"

using localslam::AttitudeHistoryBuffer;
using localslam::AttitudeHistorySample;
using localslam::HistoricalOrientationConfig;
using localslam::estimate_orientation_at_t0;
using localslam::weighted_linear_regression_at_t0;

TEST(WeightedLinRegA2, ConstantWithNoise)
{
  std::vector<double> t, y, w;
  for (int i = 0; i < 20; ++i) {
    t.push_back(i * 0.05);
    y.push_back(0.25 + ((i % 2) ? 0.001 : -0.001));
    w.push_back(1.0);
  }
  const auto r = weighted_linear_regression_at_t0(t, y, w, t.back());
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(r.intercept, 0.25, 0.01);
  EXPECT_NEAR(r.slope, 0.0, 0.05);
}

TEST(WeightedLinRegA2, ConstantAngularRate)
{
  std::vector<double> t, y, w;
  const double wdot = 0.4;
  const double y0 = -0.5;
  for (int i = 0; i < 30; ++i) {
    const double ti = i * 0.05;
    t.push_back(ti);
    y.push_back(y0 + wdot * ti);
    w.push_back(1.0);
  }
  const double t0 = t.back();
  const auto r = weighted_linear_regression_at_t0(t, y, w, t0);
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(r.intercept, y0 + wdot * t0, 1e-6);
  EXPECT_NEAR(r.slope, wdot, 1e-6);
}

TEST(WeightedLinRegA2, CausalIgnoresFuture)
{
  std::vector<double> t{0.0, 0.1, 0.2, 0.3};
  std::vector<double> y{0.0, 0.0, 0.0, 10.0};
  std::vector<double> w{1, 1, 1, 1};
  const auto r = weighted_linear_regression_at_t0(t, y, w, 0.2);
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(r.intercept, 0.0, 1e-9);
  EXPECT_EQ(r.n_used, 3u);
}

TEST(HistoricalOrientationA2, YawWrapPi)
{
  std::vector<AttitudeHistorySample> s;
  const int64_t t0 = 2'000'000'000LL;
  for (int i = 0; i < 20; ++i) {
    AttitudeHistorySample a;
    a.time_ns = t0 - (19 - i) * 50'000'000LL;
    a.roll = 0.01;
    a.pitch = -0.02;
    // Cross +π → −π in internal yaw
    a.yaw = 3.0 + 0.02 * i;
    if (a.yaw > localslam::kPi) {
      a.yaw -= 2.0 * localslam::kPi;
    }
    s.push_back(a);
  }
  HistoricalOrientationConfig cfg;
  cfg.window_s = 1.0;
  cfg.min_samples = 10;
  cfg.max_latest_age_s = 0.1;
  cfg.min_coverage_s = 0.5;
  const auto est = estimate_orientation_at_t0(s, s.back().time_ns, cfg, s.back().time_ns);
  ASSERT_TRUE(est.ok);
  EXPECT_TRUE(est.used_regression);
  EXPECT_NEAR(est.roll, 0.01, 0.02);
  EXPECT_NEAR(est.pitch, -0.02, 0.02);
}

TEST(HistoricalOrientationA2, InsufficientFallsBackSingle)
{
  std::vector<AttitudeHistorySample> s;
  AttitudeHistorySample a;
  a.time_ns = 1'000'000'000LL;
  a.roll = 0.1;
  a.pitch = 0.2;
  a.yaw = -0.3;
  s.push_back(a);
  HistoricalOrientationConfig cfg;
  cfg.min_samples = 10;
  cfg.min_coverage_s = 0.5;
  cfg.max_latest_age_s = 0.1;
  const auto est = estimate_orientation_at_t0(s, a.time_ns, cfg, a.time_ns);
  ASSERT_TRUE(est.ok);
  EXPECT_TRUE(est.used_fallback_single);
  EXPECT_DOUBLE_EQ(est.yaw, -0.3);
}

TEST(HistoricalOrientationA2, FutureSamplesDoNotAffect)
{
  std::vector<AttitudeHistorySample> s;
  for (int i = 0; i < 15; ++i) {
    AttitudeHistorySample a;
    a.time_ns = 1'000'000'000LL + i * 50'000'000LL;
    a.roll = 0.0;
    a.pitch = 0.0;
    a.yaw = 0.5;
    s.push_back(a);
  }
  // Inject future sample with huge yaw
  AttitudeHistorySample fut;
  fut.time_ns = 3'000'000'000LL;
  fut.yaw = 2.0;
  s.push_back(fut);
  HistoricalOrientationConfig cfg;
  cfg.min_samples = 10;
  cfg.min_coverage_s = 0.5;
  cfg.max_latest_age_s = 1.0;
  const int64_t t0 = 1'000'000'000LL + 14 * 50'000'000LL;
  const auto est = estimate_orientation_at_t0(s, t0, cfg, t0);
  ASSERT_TRUE(est.ok);
  EXPECT_NEAR(est.yaw, 0.5, 0.05);
}

TEST(AttitudeHistoryBufferA2, CapacityAndRetention)
{
  localslam::AttitudeHistoryBufferConfig cfg;
  cfg.capacity = 5;
  cfg.retention_s = 1.0;
  AttitudeHistoryBuffer buf(cfg);
  for (int i = 0; i < 10; ++i) {
    AttitudeHistorySample s;
    s.time_ns = i * 100'000'000LL;
    s.yaw = i;
    buf.push(s);
  }
  EXPECT_LE(buf.size(), 5u);
  const auto snap = buf.snapshot();
  ASSERT_FALSE(snap.empty());
  EXPECT_EQ(snap.back().time_ns, 900'000'000LL);
}

TEST(AttitudeHistoryBufferA2, DuplicateTimestampReplaced)
{
  AttitudeHistoryBuffer buf;
  AttitudeHistorySample s1;
  s1.time_ns = 100;
  s1.yaw = 1.0;
  AttitudeHistorySample s2 = s1;
  s2.yaw = 2.0;
  buf.push(s1);
  buf.push(s2);
  EXPECT_EQ(buf.size(), 1u);
  EXPECT_DOUBLE_EQ(buf.snapshot().front().yaw, 2.0);
}
