/**
 * NAM-A2a.6b2b.1b: historical position and linear-velocity initialization.
 */

#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "historical_position_initialization.hpp"
#include "nam_config.hpp"
#include "timestamp.hpp"

using nam::HistoricalPositionConfig;
using nam::HistoricalPositionStatus;
using nam::NamConfig;
using nam::Timestamp;
using nam::TimestampedAltitude;
using nam::TimestampedPositionXy;
using nam::TimestampedPositionXyz;
using nam::estimate_historical_altitude;
using nam::estimate_historical_position_xy;
using nam::estimate_historical_position_xy_altitude;
using nam::estimate_historical_position_xyz;
using nam::timestamp_delta_seconds;

namespace
{

constexpr Timestamp kMs = 1000000LL;

HistoricalPositionConfig test_cfg()
{
  HistoricalPositionConfig c;
  c.window_s = 3.0;
  c.min_samples = 5;
  c.min_span_s = 0.5;
  c.max_age_s = 0.3;
  return c;
}

TimestampedPositionXyz make_xyz(Timestamp t, double x, double y, double z)
{
  TimestampedPositionXyz m;
  m.stamp = t;
  m.z_xyz = arma::vec::fixed<3>({x, y, z});
  return m;
}

TimestampedPositionXy make_xy(Timestamp t, double x, double y)
{
  TimestampedPositionXy m;
  m.stamp = t;
  m.z_xy = arma::vec::fixed<2>({x, y});
  return m;
}

TimestampedAltitude make_alt(Timestamp t, double h)
{
  TimestampedAltitude m;
  m.stamp = t;
  m.altitude = h;
  return m;
}

arma::vec::fixed<3> p_at(
  const arma::vec::fixed<3> & p0, const arma::vec::fixed<3> & v0, double tau)
{
  return p0 + v0 * tau;
}

// Independent uniform-weight OLS at tau=0 (scalar axis).
void independent_ols(
  const std::vector<double> & tau, const std::vector<double> & y,
  double & y0, double & slope)
{
  const std::size_t n = tau.size();
  double st = 0, st2 = 0, sy = 0, sty = 0;
  for (std::size_t i = 0; i < n; ++i) {
    st += tau[i];
    st2 += tau[i] * tau[i];
    sy += y[i];
    sty += tau[i] * y[i];
  }
  const double nn = static_cast<double>(n);
  const double det = nn * st2 - st * st;
  y0 = (st2 * sy - st * sty) / det;
  slope = (-st * sy + nn * sty) / det;
}

}  // namespace

TEST(NamHistoricalPosition, StationaryXyz)
{
  const arma::vec::fixed<3> p0({12.5, -7.0, 3.25});
  const Timestamp t0 = 2000 * kMs;
  std::vector<TimestampedPositionXyz> hist;
  for (int i = 0; i < 10; ++i) {
    hist.push_back(make_xyz(t0 - (9 - i) * 100 * kMs, p0(0), p0(1), p0(2)));
  }
  auto r = estimate_historical_position_xyz(hist, t0, test_cfg());
  ASSERT_EQ(r.status, HistoricalPositionStatus::Ok);
  EXPECT_LT(arma::norm(r.p_W - p0), 1e-12);
  EXPECT_LT(arma::norm(r.v_W), 1e-12);
  EXPECT_LT(r.residual_rms_m, 1e-12);
  EXPECT_TRUE(r.used_position_centering);
  std::cout << "NAM_A2A6B2B1B_STAT_P_ERR=" << arma::norm(r.p_W - p0)
            << " V_ERR=" << arma::norm(r.v_W) << std::endl;
}

TEST(NamHistoricalPosition, ConstantVelocityXyz)
{
  const arma::vec::fixed<3> p0({100.0, -50.0, 20.0});
  const arma::vec::fixed<3> v0({1.5, -0.75, 0.25});
  const Timestamp t0 = 5000 * kMs;
  std::vector<TimestampedPositionXyz> hist;
  for (Timestamp t = 2000 * kMs; t <= t0; t += 200 * kMs) {
    double age = 0.0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, t, age));
    const auto p = p_at(p0, v0, -age);
    hist.push_back(make_xyz(t, p(0), p(1), p(2)));
  }
  auto r = estimate_historical_position_xyz(hist, t0, test_cfg());
  ASSERT_EQ(r.status, HistoricalPositionStatus::Ok);
  const double pe = arma::norm(r.p_W - p0);
  const double ve = arma::norm(r.v_W - v0);
  EXPECT_LT(pe, 1e-11);
  EXPECT_LT(ve, 1e-11);
  std::cout << "NAM_A2A6B2B1B_CV_P_ERR=" << pe << " V_ERR=" << ve << std::endl;
}

TEST(NamHistoricalPosition, SplitXyAltitude)
{
  const arma::vec::fixed<3> p0({5.0, 8.0, 12.0});
  const arma::vec::fixed<3> v0({0.5, -0.3, 0.4});
  const Timestamp t0 = 4000 * kMs;
  std::vector<TimestampedPositionXy> xy;
  std::vector<TimestampedAltitude> alt;
  std::vector<TimestampedPositionXyz> xyz;
  // XY at 10 Hz, altitude at ~7 Hz, irregular
  for (Timestamp t = 1000 * kMs; t <= t0; t += 100 * kMs) {
    double age = 0.0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, t, age));
    const auto p = p_at(p0, v0, -age);
    xy.push_back(make_xy(t, p(0), p(1)));
    xyz.push_back(make_xyz(t, p(0), p(1), p(2)));
  }
  for (Timestamp t = 1100 * kMs; t <= t0; t += 140 * kMs) {
    double age = 0.0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, t, age));
    const auto p = p_at(p0, v0, -age);
    alt.push_back(make_alt(t, p(2)));
  }
  auto split =
    estimate_historical_position_xy_altitude(xy, alt, t0, test_cfg());
  ASSERT_TRUE(split.complete_ok());
  auto xyz_r = estimate_historical_position_xyz(xyz, t0, test_cfg());
  ASSERT_TRUE(xyz_r.ok());
  nam::HistoricalTranslationEstimate assembled;
  ASSERT_TRUE(split.try_assemble_complete(assembled));
  EXPECT_LT(arma::norm(assembled.p_W - p0), 1e-10);
  EXPECT_LT(arma::norm(assembled.v_W - v0), 1e-10);
  EXPECT_LT(arma::norm(assembled.p_W - xyz_r.p_W), 1e-9);
  EXPECT_LT(arma::norm(assembled.v_W - xyz_r.v_W), 1e-9);
  std::cout << "NAM_A2A6B2B1B_SPLIT_P_ERR=" << arma::norm(assembled.p_W - p0)
            << " V_ERR=" << arma::norm(assembled.v_W - v0) << std::endl;
}

TEST(NamHistoricalPosition, AltitudeSigns)
{
  const Timestamp t0 = 3000 * kMs;
  auto cfg = test_cfg();
  cfg.min_span_s = 0.4;
  for (double vz : {0.8, -0.6, 0.0}) {
    std::vector<TimestampedAltitude> hist;
    const double h0 = 40.0;
    for (Timestamp t = 2000 * kMs; t <= t0; t += 100 * kMs) {
      double age = 0.0;
      ASSERT_TRUE(timestamp_delta_seconds(t0, t, age));
      hist.push_back(make_alt(t, h0 + vz * (-age)));
    }
    auto r = estimate_historical_altitude(hist, t0, cfg);
    ASSERT_EQ(r.status, HistoricalPositionStatus::Ok) << vz;
    EXPECT_NEAR(r.altitude, h0, 1e-11);
    EXPECT_NEAR(r.v_z, vz, 1e-11);
  }
}

TEST(NamHistoricalPosition, IrregularAndExtrapolation)
{
  const arma::vec::fixed<3> p0({1.0, 2.0, 3.0});
  const arma::vec::fixed<3> v0({2.0, -1.0, 0.5});
  const Timestamp t0 = 2500 * kMs;
  std::vector<Timestamp> stamps = {
    500 * kMs, 700 * kMs, 1100 * kMs, 1500 * kMs, 1900 * kMs, 2300 * kMs};
  std::vector<TimestampedPositionXyz> hist;
  for (Timestamp t : stamps) {
    double age = 0.0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, t, age));
    const auto p = p_at(p0, v0, -age);
    hist.push_back(make_xyz(t, p(0), p(1), p(2)));
  }
  auto cfg = test_cfg();
  cfg.max_age_s = 0.25;
  cfg.min_span_s = 1.0;
  auto r = estimate_historical_position_xyz(hist, t0, cfg);
  ASSERT_EQ(r.status, HistoricalPositionStatus::Ok);
  EXPECT_NEAR(r.newest_age_s, 0.2, 1e-9);
  EXPECT_LT(arma::norm(r.p_W - p0), 1e-10);
  EXPECT_LT(arma::norm(r.v_W - v0), 1e-10);
  std::cout << "NAM_A2A6B2B1B_EXTRAP_P_ERR=" << arma::norm(r.p_W - p0)
            << " AGE=" << r.newest_age_s << std::endl;
}

TEST(NamHistoricalPosition, CausalWindowNegativeControl)
{
  const arma::vec::fixed<3> p0({0.0, 0.0, 1.0});
  const arma::vec::fixed<3> v0({1.0, 0.0, 0.0});
  const Timestamp t0 = 3000 * kMs;
  std::vector<TimestampedPositionXyz> hist;
  hist.push_back(make_xyz(t0 - 5000 * kMs, 999.0, 999.0, 999.0));  // old
  for (Timestamp t = 1000 * kMs; t <= t0; t += 200 * kMs) {
    double age = 0.0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, t, age));
    const auto p = p_at(p0, v0, -age);
    hist.push_back(make_xyz(t, p(0), p(1), p(2)));
  }
  hist.push_back(make_xyz(t0 + 100 * kMs, -999.0, -999.0, -999.0));  // future
  auto r = estimate_historical_position_xyz(hist, t0, test_cfg());
  ASSERT_EQ(r.status, HistoricalPositionStatus::Ok);
  EXPECT_GE(r.n_excluded_window, 2u);
  EXPECT_LT(arma::norm(r.p_W - p0), 1e-10);
  EXPECT_LT(arma::norm(r.v_W - v0), 1e-10);
}

TEST(NamHistoricalPosition, ReadinessAndInvalid)
{
  auto cfg = test_cfg();
  cfg.min_samples = 5;
  cfg.min_span_s = 1.0;
  cfg.max_age_s = 0.1;
  const Timestamp t0 = 5000 * kMs;

  std::vector<TimestampedPositionXyz> few;
  for (int i = 0; i < 3; ++i) {
    few.push_back(make_xyz(t0 - (2 - i) * 500 * kMs, 0, 0, 0));
  }
  EXPECT_EQ(
    estimate_historical_position_xyz(few, t0, cfg).status,
    HistoricalPositionStatus::InsufficientSamples);

  std::vector<TimestampedPositionXyz> short_span;
  for (int i = 0; i < 8; ++i) {
    short_span.push_back(make_xyz(t0 - (7 - i) * 50 * kMs, 0, 0, 0));
  }
  EXPECT_EQ(
    estimate_historical_position_xyz(short_span, t0, cfg).status,
    HistoricalPositionStatus::InsufficientSpan);

  std::vector<TimestampedPositionXyz> stale;
  for (int i = 0; i < 10; ++i) {
    stale.push_back(make_xyz(t0 - 500 * kMs - (9 - i) * 200 * kMs, 0, 0, 0));
  }
  EXPECT_EQ(
    estimate_historical_position_xyz(stale, t0, cfg).status,
    HistoricalPositionStatus::StaleHistory);

  std::vector<TimestampedPositionXyz> dups = {
    make_xyz(t0 - 100 * kMs, 0, 0, 0), make_xyz(t0 - 100 * kMs, 1, 0, 0)};
  EXPECT_EQ(
    estimate_historical_position_xyz(dups, t0, cfg).status,
    HistoricalPositionStatus::DuplicateTimestamps);

  std::vector<TimestampedPositionXyz> ooo = {
    make_xyz(t0 - 50 * kMs, 0, 0, 0), make_xyz(t0 - 100 * kMs, 0, 0, 0)};
  EXPECT_EQ(
    estimate_historical_position_xyz(ooo, t0, cfg).status,
    HistoricalPositionStatus::Nonchronological);

  auto bad = make_xyz(t0, 0, 0, 0);
  bad.z_xyz(0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    estimate_historical_position_xyz({bad}, t0, cfg).status,
    HistoricalPositionStatus::InvalidInput);
}

TEST(NamHistoricalPosition, PartialSplitHistory)
{
  const Timestamp t0 = 4000 * kMs;
  auto cfg = test_cfg();
  cfg.min_span_s = 0.5;
  cfg.max_age_s = 0.2;

  std::vector<TimestampedPositionXy> good_xy;
  for (Timestamp t = 2000 * kMs; t <= t0; t += 200 * kMs) {
    good_xy.push_back(make_xy(t, 1.0, 2.0));
  }
  std::vector<TimestampedAltitude> good_alt;
  for (Timestamp t = 2000 * kMs; t <= t0; t += 250 * kMs) {
    good_alt.push_back(make_alt(t, 5.0));
  }
  std::vector<TimestampedAltitude> few_alt = {
    make_alt(t0 - 100 * kMs, 5.0), make_alt(t0, 5.0)};
  std::vector<TimestampedAltitude> stale_alt;
  for (Timestamp t = 1000 * kMs; t <= 3000 * kMs; t += 200 * kMs) {
    stale_alt.push_back(make_alt(t, 5.0));
  }
  std::vector<TimestampedPositionXy> bad_xy = {
    make_xy(t0 - 50 * kMs, 0, 0), make_xy(t0 - 100 * kMs, 0, 0)};

  auto both = estimate_historical_position_xy_altitude(
    good_xy, good_alt, t0, cfg);
  EXPECT_TRUE(both.horizontal.ok());
  EXPECT_TRUE(both.vertical.ok());
  EXPECT_TRUE(both.complete_ok());

  auto xy_only = estimate_historical_position_xy_altitude(
    good_xy, few_alt, t0, cfg);
  EXPECT_TRUE(xy_only.horizontal.ok());
  EXPECT_FALSE(xy_only.vertical.ok());
  EXPECT_FALSE(xy_only.complete_ok());
  nam::HistoricalTranslationEstimate junk;
  junk.p_W.fill(42.0);
  junk.v_W.fill(7.0);
  EXPECT_FALSE(xy_only.try_assemble_complete(junk));
  EXPECT_DOUBLE_EQ(junk.p_W(0), 42.0);
  EXPECT_DOUBLE_EQ(junk.v_W(0), 7.0);

  auto xy_stale_z = estimate_historical_position_xy_altitude(
    good_xy, stale_alt, t0, cfg);
  EXPECT_TRUE(xy_stale_z.horizontal.ok());
  EXPECT_EQ(xy_stale_z.vertical.status, HistoricalPositionStatus::StaleHistory);
  EXPECT_FALSE(xy_stale_z.complete_ok());

  auto z_only = estimate_historical_position_xy_altitude(
    bad_xy, good_alt, t0, cfg);
  EXPECT_FALSE(z_only.horizontal.ok());
  EXPECT_TRUE(z_only.vertical.ok());
  EXPECT_FALSE(z_only.complete_ok());
}

TEST(NamHistoricalPosition, LargeCoordinatesAndIndependentOls)
{
  const arma::vec::fixed<3> offset({1.0e5, -2.0e5, 3.0e4});
  const arma::vec::fixed<3> p0 = offset + arma::vec::fixed<3>({1.0, 2.0, 3.0});
  const arma::vec::fixed<3> v0({0.2, -0.1, 0.05});
  const Timestamp t0 = static_cast<Timestamp>(1.7e18);  // large absolute
  // Keep relative history short and in-domain
  std::vector<TimestampedPositionXyz> hist;
  std::vector<double> tau;
  std::vector<std::array<double, 3>> y;
  for (int i = 0; i < 12; ++i) {
    const Timestamp t = t0 - (11 - i) * 150 * kMs;
    double age = 0.0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, t, age));
    const auto p = p_at(p0, v0, -age);
    hist.push_back(make_xyz(t, p(0), p(1), p(2)));
    tau.push_back(-age);
    y.push_back({p(0), p(1), p(2)});
  }
  auto r = estimate_historical_position_xyz(hist, t0, test_cfg());
  ASSERT_EQ(r.status, HistoricalPositionStatus::Ok);

  arma::vec::fixed<3> p_ref, v_ref;
  for (int a = 0; a < 3; ++a) {
    std::vector<double> ya;
    for (const auto & row : y) {
      ya.push_back(row[static_cast<std::size_t>(a)]);
    }
    independent_ols(tau, ya, p_ref(a), v_ref(a));
  }
  EXPECT_LT(arma::norm(r.p_W - p_ref), 1e-8);
  EXPECT_LT(arma::norm(r.v_W - v_ref), 1e-9);

  // Translation equivariance
  std::vector<TimestampedPositionXyz> hist2;
  const arma::vec::fixed<3> shift({1000.0, -500.0, 250.0});
  for (const auto & m : hist) {
    hist2.push_back(make_xyz(
      m.stamp, m.z_xyz(0) + shift(0), m.z_xyz(1) + shift(1),
      m.z_xyz(2) + shift(2)));
  }
  auto r2 = estimate_historical_position_xyz(hist2, t0, test_cfg());
  ASSERT_TRUE(r2.ok());
  EXPECT_LT(arma::norm(r2.p_W - (r.p_W + shift)), 1e-8);
  EXPECT_LT(arma::norm(r2.v_W - r.v_W), 1e-10);
  std::cout << "NAM_A2A6B2B1B_OLS_P_ERR=" << arma::norm(r.p_W - p_ref)
            << " V_ERR=" << arma::norm(r.v_W - v_ref)
            << " TRANS_P=" << arma::norm(r2.p_W - (r.p_W + shift)) << std::endl;
}

TEST(NamHistoricalPosition, VelocityAidingIndependence)
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.measurements.Velocity_aiding_enable = false;
  EXPECT_TRUE(c.is_valid());
  auto cfg = c.historical_position_config();
  const Timestamp t0 = 3000 * kMs;
  std::vector<TimestampedPositionXyz> hist;
  for (int i = 0; i < 10; ++i) {
    hist.push_back(make_xyz(t0 - (9 - i) * 200 * kMs, 1.0, 2.0, 3.0));
  }
  auto r = estimate_historical_position_xyz(hist, t0, cfg);
  ASSERT_EQ(r.status, HistoricalPositionStatus::Ok);
  EXPECT_LT(arma::norm(r.v_W), 1e-12);
}

TEST(NamHistoricalPosition, NoisyCharacterization)
{
  constexpr unsigned seed0 = 11;
  constexpr int n_seeds = 8;
  const arma::vec::fixed<3> p0({10.0, -5.0, 2.0});
  const double sigma = 0.3;
  const Timestamp t0 = 3000 * kMs;
  double sum_latest = 0, sum_fit = 0, sum_fd = 0, sum_hv = 0;
  for (int s = 0; s < n_seeds; ++s) {
    std::mt19937 rng(seed0 + static_cast<unsigned>(s));
    std::normal_distribution<double> nd(0.0, sigma);
    std::vector<TimestampedPositionXyz> hist;
    for (int i = 0; i < 16; ++i) {
      const Timestamp t = t0 - (15 - i) * 100 * kMs;
      hist.push_back(make_xyz(
        t, p0(0) + nd(rng), p0(1) + nd(rng), p0(2) + nd(rng)));
    }
    // Latest at t0
    hist.back() = make_xyz(
      t0, p0(0) + nd(rng), p0(1) + nd(rng), p0(2) + nd(rng));
    auto r = estimate_historical_position_xyz(hist, t0, test_cfg());
    ASSERT_TRUE(r.ok());
    sum_latest += arma::norm(hist.back().z_xyz - p0);
    sum_fit += arma::norm(r.p_W - p0);
    // Two-sample FD velocity using last two samples at t0 and t0-0.1
    const auto & a = hist[hist.size() - 2];
    const auto & b = hist.back();
    arma::vec::fixed<3> v_fd = (b.z_xyz - a.z_xyz) / 0.1;
    sum_fd += arma::norm(v_fd);  // true v=0
    sum_hv += arma::norm(r.v_W);
  }
  std::cout << "NAM_A2A6B2B1B_NOISE_SEEDS=" << n_seeds
            << " LATEST_P=" << (sum_latest / n_seeds)
            << " FIT_P=" << (sum_fit / n_seeds)
            << " FD_V=" << (sum_fd / n_seeds)
            << " HIST_V=" << (sum_hv / n_seeds) << std::endl;
}

TEST(NamHistoricalPosition, AcceleratingTrajectory)
{
  const arma::vec::fixed<3> p0({0.0, 0.0, 0.0});
  const arma::vec::fixed<3> v0({10.0, 0.0, 0.0});
  const arma::vec::fixed<3> a({2.0, 0.0, 0.0});
  const Timestamp t0 = 10000 * kMs;
  std::cout << "NAM_A2A6B2B1B_ACCEL_TABLE" << std::endl;
  for (double W : {1.0, 2.0, 3.0}) {
    HistoricalPositionConfig cfg;
    cfg.window_s = W;
    cfg.min_samples = 5;
    cfg.min_span_s = std::min(0.5, W * 0.5);
    cfg.max_age_s = 0.05;
    std::vector<TimestampedPositionXyz> hist;
    const int n = static_cast<int>(W / 0.05) + 1;
    for (int i = 0; i < n; ++i) {
      const double age = W - i * 0.05;
      const Timestamp t = t0 - static_cast<Timestamp>(std::llround(age * 1e9));
      const double tau = -age;
      const arma::vec::fixed<3> p =
        p0 + v0 * tau + 0.5 * a * (tau * tau);
      hist.push_back(make_xyz(t, p(0), p(1), p(2)));
    }
    // Ensure last at t0
    hist.back() = make_xyz(t0, p0(0), p0(1), p0(2));
    auto r = estimate_historical_position_xyz(hist, t0, cfg);
    ASSERT_TRUE(r.ok()) << W;
    const double p_bias = r.p_W(0) - p0(0);
    const double v_bias = r.v_W(0) - v0(0);
    // Continuous limits: p_bias ≈ -a W^2/12, v_bias ≈ -a W/2
    const double p_cont = -a(0) * W * W / 12.0;
    const double v_cont = -a(0) * W / 2.0;
    std::cout << " W=" << W << " P_BIAS=" << p_bias << " (cont " << p_cont
              << ") V_BIAS=" << v_bias << " (cont " << v_cont
              << ") RMS=" << r.residual_rms_m << std::endl;
    EXPECT_NEAR(p_bias, p_cont, 0.05 * std::abs(p_cont) + 0.01);
    EXPECT_NEAR(v_bias, v_cont, 0.05 * std::abs(v_cont) + 0.05);
  }
}

TEST(NamHistoricalPosition, ConfigConsumption)
{
  NamConfig c = NamConfig::ShippedDefaults();
  EXPECT_DOUBLE_EQ(c.historical_position.Initialization_position_history_s, 3.0);
  EXPECT_EQ(c.historical_position.Initialization_position_history_min_samples, 5);
  EXPECT_TRUE(c.historical_position.is_valid());

  c.historical_position.Initialization_position_history_min_samples = 1;
  EXPECT_FALSE(c.historical_position.is_valid());
  c = NamConfig::ShippedDefaults();
  c.historical_position.Initialization_position_history_min_span_s = 5.0;
  EXPECT_FALSE(c.historical_position.is_valid());

  const Timestamp t0 = 2000 * kMs;
  std::vector<TimestampedPositionXyz> hist;
  for (int i = 0; i < 8; ++i) {
    hist.push_back(make_xyz(t0 - (7 - i) * 100 * kMs, 0, 0, 0));
  }
  HistoricalPositionConfig a = test_cfg();
  a.min_samples = 5;
  a.min_span_s = 0.5;
  HistoricalPositionConfig b = a;
  b.min_samples = 20;
  EXPECT_EQ(
    estimate_historical_position_xyz(hist, t0, a).status,
    HistoricalPositionStatus::Ok);
  EXPECT_EQ(
    estimate_historical_position_xyz(hist, t0, b).status,
    HistoricalPositionStatus::InsufficientSamples);
}
