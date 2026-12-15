/**
 * VSLAM-LS-INIT-A3: external XY history buffer + origin regression.
 */

#include <cmath>
#include <vector>

#include <gtest/gtest.h>

#include "external_xy_history_buffer.hpp"
#include "historical_external_xy.hpp"
#include "historical_external_velocity.hpp"
#include "external_xy_frame.hpp"

using localslam::ExternalXyHistoryBuffer;
using localslam::ExternalXyHistorySample;
using localslam::HistoricalExternalXyConfig;
using localslam::estimate_external_xy_origin_at_t0;
using localslam::make_delayed_external_xy_origin;
using localslam::external_n_to_internal_l;
using localslam::external_xy_measurement_internal;

namespace
{

ExternalXyHistorySample S(int64_t t_ns, double x, double y)
{
  ExternalXyHistorySample s;
  s.time_ns = t_ns;
  s.x_n = x;
  s.y_n = y;
  return s;
}

}  // namespace

TEST(HistoricalExternalXyA3, StationaryNoisyRegression)
{
  std::vector<ExternalXyHistorySample> samples;
  const int64_t t0 = 5'000'000'000LL;
  for (int i = 0; i < 20; ++i) {
    const int64_t t = t0 - static_cast<int64_t>((19 - i) * 0.05 * 1e9);
    const double n = (i % 2 == 0) ? 0.02 : -0.02;
    samples.push_back(S(t, 10.0 + n, -3.0 - n));
  }
  HistoricalExternalXyConfig cfg;
  cfg.window_s = 2.0;
  cfg.min_samples = 5;
  cfg.max_latest_age_s = 0.3;
  cfg.min_coverage_s = 0.5;
  const auto r = estimate_external_xy_origin_at_t0(samples, t0, cfg, t0);
  ASSERT_TRUE(r.ok);
  EXPECT_TRUE(r.used_regression);
  EXPECT_FALSE(r.used_fallback_single);
  EXPECT_NEAR(r.ref_n_x, 10.0, 0.05);
  EXPECT_NEAR(r.ref_n_y, -3.0, 0.05);
}

TEST(HistoricalExternalXyA3, ConstantVelocityOriginAtT0)
{
  std::vector<ExternalXyHistorySample> samples;
  const int64_t t0 = 3'000'000'000LL;
  // x = 2 + 1.5*(t-t0), y = -1 + 0.5*(t-t0); samples in past
  for (int i = 0; i < 15; ++i) {
    const double tau = -1.0 + i * (1.0 / 14.0);  // [-1, 0]
    const int64_t t = t0 + static_cast<int64_t>(tau * 1e9);
    samples.push_back(S(t, 2.0 + 1.5 * tau, -1.0 + 0.5 * tau));
  }
  HistoricalExternalXyConfig cfg;
  const auto r = estimate_external_xy_origin_at_t0(samples, t0, cfg, t0);
  ASSERT_TRUE(r.ok);
  EXPECT_TRUE(r.used_regression);
  EXPECT_NEAR(r.ref_n_x, 2.0, 1e-6);
  EXPECT_NEAR(r.ref_n_y, -1.0, 1e-6);
}

TEST(HistoricalExternalXyA3, FutureSamplesIgnored)
{
  std::vector<ExternalXyHistorySample> samples;
  const int64_t t0 = 2'000'000'000LL;
  for (int i = 0; i < 10; ++i) {
    samples.push_back(S(t0 - (10 - i) * 100'000'000LL, 1.0, 2.0));
  }
  // Contaminate with future samples far away
  samples.push_back(S(t0 + 500'000'000LL, 100.0, 200.0));
  samples.push_back(S(t0 + 800'000'000LL, 100.0, 200.0));
  HistoricalExternalXyConfig cfg;
  const auto r = estimate_external_xy_origin_at_t0(samples, t0, cfg, t0);
  ASSERT_TRUE(r.ok);
  EXPECT_NEAR(r.ref_n_x, 1.0, 0.05);
  EXPECT_NEAR(r.ref_n_y, 2.0, 0.05);
}

TEST(HistoricalExternalXyA3, DuplicateAndOutOfOrderBuffer)
{
  ExternalXyHistoryBuffer buf;
  buf.push(S(300, 3, 0));
  buf.push(S(100, 1, 0));
  buf.push(S(200, 2, 0));
  buf.push(S(200, 2.5, 0));  // duplicate replace
  const auto snap = buf.snapshot();
  ASSERT_EQ(snap.size(), 3u);
  EXPECT_EQ(snap[0].time_ns, 100);
  EXPECT_EQ(snap[1].time_ns, 200);
  EXPECT_NEAR(snap[1].x_n, 2.5, 1e-12);
  EXPECT_EQ(snap[2].time_ns, 300);
}

TEST(HistoricalExternalXyA3, InsufficientHistoryRejectOrFallback)
{
  std::vector<ExternalXyHistorySample> samples;
  const int64_t t0 = 1'000'000'000LL;
  samples.push_back(S(t0 - 10'000'000LL, 4.0, 5.0));
  HistoricalExternalXyConfig cfg;
  cfg.min_samples = 5;
  cfg.min_coverage_s = 0.5;
  const auto r = estimate_external_xy_origin_at_t0(samples, t0, cfg, t0);
  ASSERT_TRUE(r.ok);
  EXPECT_TRUE(r.used_fallback_single);
  EXPECT_NEAR(r.ref_n_x, 4.0, 1e-12);
  EXPECT_NEAR(r.ref_n_y, 5.0, 1e-12);
}

TEST(HistoricalExternalXyA3, StaleSingleSampleRejected)
{
  std::vector<ExternalXyHistorySample> samples;
  const int64_t t0 = 1'000'000'000LL;
  samples.push_back(S(t0 - 2'000'000'000LL, 4.0, 5.0));  // 2s old
  HistoricalExternalXyConfig cfg;
  cfg.max_latest_age_s = 0.3;
  cfg.single_sample_max_dt_s = 0.3;
  const auto r = estimate_external_xy_origin_at_t0(samples, t0, cfg, t0);
  EXPECT_FALSE(r.ok);
}

TEST(HistoricalExternalXyA3, DelayedOriginNoTeleportMath)
{
  const auto d = make_delayed_external_xy_origin(12.0, -4.0, 1.5, -0.25, 9);
  ASSERT_TRUE(d.ok);
  EXPECT_NEAR(d.ref_n_x, 12.0, 1e-12);
  EXPECT_NEAR(d.ref_n_y, -4.0, 1e-12);
  EXPECT_NEAR(d.ref_l_x, 1.5, 1e-12);
  EXPECT_NEAR(d.ref_l_y, -0.25, 1e-12);

  double z_x = 0, z_y = 0;
  // At t1, z_L must equal internal position (zero innovation).
  external_xy_measurement_internal(
    12.0, -4.0, d.ref_n_x, d.ref_n_y, d.ref_l_x, d.ref_l_y, z_x, z_y);
  EXPECT_NEAR(z_x, 1.5, 1e-12);
  EXPECT_NEAR(z_y, -0.25, 1e-12);
}

TEST(ExternalXyFrameA3, FixedCIndependentOfYaw)
{
  double xl, yl;
  external_n_to_internal_l(3.0, 4.0, xl, yl);
  EXPECT_NEAR(xl, 3.0, 1e-12);
  EXPECT_NEAR(yl, -4.0, 1e-12);

  // Same C for any yaw — conversion does not take yaw.
  double z_x = 0, z_y = 0;
  external_xy_measurement_internal(5.0, 1.0, 1.0, 1.0, 0.0, 0.0, z_x, z_y);
  EXPECT_NEAR(z_x, 4.0, 1e-12);
  EXPECT_NEAR(z_y, -0.0, 1e-12);
}

TEST(HistoricalExternalVelocity, CausalDistinctSamplesAtIrregularTimes)
{
  using localslam::ExternalXyHistorySample;
  constexpr int64_t epoch = 5000000000;
  std::vector<ExternalXyHistorySample> samples;
  for (const int64_t offset : {0LL, -800000000LL, -2100000000LL, -2400000000LL, -1300000000LL}) {
    const double t = offset * 1e-9;
    samples.push_back({epoch + offset, 420000.0 - 15.0*t, 1800000.0 + 20.0*t});
  }
  samples.push_back(samples.front());
  samples.push_back({epoch + 1, 1e9, -1e9});
  samples.push_back({epoch - 3000000001, 1e9, -1e9});
  samples.push_back({epoch - 200000000, std::nan(""), 0.0});
  const auto velocity = localslam::estimate_external_velocity(samples, epoch, 5, 0.3);
  EXPECT_EQ(velocity.fallback, nullptr);
  EXPECT_EQ(velocity.count, 5u);
  EXPECT_NEAR(velocity.enu[0], -15.0, 1e-8);
  EXPECT_NEAR(velocity.enu[1], 20.0, 1e-8);
}

TEST(HistoricalExternalVelocity, MissingShortAndStaleHistoriesFallBackToZero)
{
  constexpr int64_t epoch = 5000000000;
  std::vector<localslam::ExternalXyHistorySample> samples;
  EXPECT_STREQ(localslam::estimate_external_velocity(samples, epoch, 5, 0.3).fallback,
               "no_causal_samples");
  for (int i = 0; i < 5; ++i) {
    samples.push_back({epoch - i*100000000, double(i), double(i)});
  }
  EXPECT_STREQ(localslam::estimate_external_velocity(samples, epoch, 5, 0.3).fallback,
               "insufficient_history");
  const auto stale = localslam::estimate_external_velocity(samples, epoch+400000000, 5, 0.3);
  EXPECT_STREQ(stale.fallback, "stale_history");
  EXPECT_DOUBLE_EQ(stale.enu[0], 0.0);
  EXPECT_DOUBLE_EQ(stale.enu[1], 0.0);
}
