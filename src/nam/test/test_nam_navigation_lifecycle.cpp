/**
 * NAM-A2a.6b2b.3 Gate B: NavigationLifecycle.
 */

#include <algorithm>
#include <cmath>
#include <iostream>
#include <vector>

#include <gtest/gtest.h>

#include "nam_config.hpp"
#include "navigation_lifecycle.hpp"
#include "quaternion_math.hpp"
#include "timestamp.hpp"

using nam::ActivationRequestStatus;
using nam::LifecyclePhase;
using nam::MeasurementIdentity;
using nam::NamConfig;
using nam::NavigationLifecycle;
using nam::PositionInitializationPath;
using nam::ProcessorStatus;
using nam::Timestamp;
using nam::TimestampedAltitude;
using nam::TimestampedAttitude;
using nam::TimestampedNavigationMeasurement;
using nam::TimestampedPositionXy;
using nam::TimestampedPositionXyz;
using nam::TimestampedVelocityWorld;
using nam::quat_align_sign;
using nam::quat_conjugate;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_log_map;
using nam::quat_multiply;
using nam::timestamp_delta_seconds;

namespace
{

constexpr Timestamp kMs = 1000000LL;

MeasurementIdentity id_of(std::uint64_t src, std::uint64_t obs)
{
  return MeasurementIdentity{src, obs};
}

arma::vec::fixed<4> q_at(double t_s, const arma::vec::fixed<3> & omega)
{
  arma::vec::fixed<3> phi = 0.5 * omega * t_s;  // half-angle for Exp? Use Exp(omega*t)
  // q(t) = Exp(omega * t) ⊗ q0 with Exp of rotation vector = omega*t
  arma::vec::fixed<3> rot = omega * t_s;
  arma::vec::fixed<4> dq;
  EXPECT_TRUE(quat_exp_map(rot, dq));
  return dq;
}

arma::vec::fixed<3> p_at(
  const arma::vec::fixed<3> & p0, const arma::vec::fixed<3> & v0, double tau)
{
  return p0 + v0 * tau;
}

double att_err(const arma::vec::fixed<4> & q_est, const arma::vec::fixed<4> & q_true)
{
  const arma::vec::fixed<4> qa = quat_align_sign(q_est, q_true);
  const arma::vec::fixed<4> rel =
    quat_multiply(quat_conjugate(q_true), qa);
  arma::vec::fixed<3> phi;
  EXPECT_TRUE(quat_log_map(rel, phi));
  return arma::norm(phi);
}

NamConfig hist_cfg(bool vel_aid = false, int pos_mode = 0)
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.lifecycle.Initialization_mode = 1;
  c.lifecycle.Position_initialization_mode = pos_mode;  // 0 XYZ, 1 XY+alt
  c.measurements.Velocity_aiding_enable = vel_aid;
  c.historical_attitude.Initialization_attitude_history_s = 1.0;
  c.historical_attitude.Initialization_attitude_history_min_samples = 5;
  c.historical_attitude.Initialization_attitude_history_min_span_s = 0.3;
  c.historical_attitude.Initialization_attitude_max_age_s = 0.2;
  c.historical_position.Initialization_position_history_s = 2.0;
  c.historical_position.Initialization_position_history_min_samples = 5;
  c.historical_position.Initialization_position_history_min_span_s = 0.5;
  c.historical_position.Initialization_position_max_age_s = 0.25;
  // Nonzero reorder window so distinct types may share a timestamp.
  c.measurement_buffering.Measurement_reorder_window_ms = 50.0;
  c.process_noise.sigma_alpha = 0.05;
  c.process_noise.sigma_accel = 0.2;
  // Legacy lifecycle tests exercise init/buffer paths under S0 dispatch.
  c.estimator_cycle.Estimator_cycle_enable = false;
  return c;
}

TimestampedAttitude make_att(Timestamp t, std::uint64_t obs, const arma::vec::fixed<4> & q)
{
  TimestampedAttitude a;
  a.stamp = t;
  a.q_WB = q;
  a.identity = id_of(1, obs);
  return a;
}

TimestampedPositionXyz make_xyz(
  Timestamp t, std::uint64_t obs, const arma::vec::fixed<3> & p)
{
  TimestampedPositionXyz m;
  m.stamp = t;
  m.z_xyz = p;
  m.identity = id_of(2, obs);
  return m;
}

TimestampedPositionXy make_xy(
  Timestamp t, std::uint64_t obs, double x, double y)
{
  TimestampedPositionXy m;
  m.stamp = t;
  m.z_xy = arma::vec::fixed<2>({x, y});
  m.identity = id_of(3, obs);
  return m;
}

TimestampedAltitude make_alt(Timestamp t, std::uint64_t obs, double z)
{
  TimestampedAltitude m;
  m.stamp = t;
  m.altitude = z;
  m.identity = id_of(4, obs);
  return m;
}

TimestampedVelocityWorld make_vel(
  Timestamp t, std::uint64_t obs, const arma::vec::fixed<3> & v)
{
  TimestampedVelocityWorld m;
  m.stamp = t;
  m.velocity = v;
  m.identity = id_of(5, obs);
  return m;
}

void feed_xyz_history(
  NavigationLifecycle & life, Timestamp t0, const arma::vec::fixed<3> & p0,
  const arma::vec::fixed<3> & v0, const arma::vec::fixed<3> & omega,
  int n_att = 20, int n_pos = 12)
{
  // Merge chronologically — never submit older stamps after newer ones.
  struct Item
  {
    Timestamp t;
    int kind;  // 0 att, 1 xyz
  };
  std::vector<Item> items;
  for (int i = 0; i < n_att; ++i) {
    items.push_back({t0 - (n_att - 1 - i) * 50 * kMs, 0});
  }
  for (int i = 0; i < n_pos; ++i) {
    items.push_back({t0 - (n_pos - 1 - i) * 100 * kMs, 1});
  }
  std::sort(items.begin(), items.end(), [](const Item & a, const Item & b) {
    if (a.t != b.t) {
      return a.t < b.t;
    }
    return a.kind < b.kind;
  });
  std::uint64_t ia = 0, ip = 0;
  for (const auto & it : items) {
    double age = 0.0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, it.t, age));
    if (it.kind == 0) {
      life.submit(make_att(it.t, ++ia, q_at(-age, omega)));
    } else {
      life.submit(make_xyz(it.t, ++ip, p_at(p0, v0, -age)));
    }
  }
}

}  // namespace

TEST(NamNavigationLifecycle, PreActivationNoEstimator)
{
  auto cfg = hist_cfg(false, 0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 5000 * kMs;
  const arma::vec::fixed<3> p0({10, -4, 2});
  const arma::vec::fixed<3> v0({1, 0.5, -0.2});
  const arma::vec::fixed<3> omega({0, 0, 0.1});
  feed_xyz_history(life, t0, p0, v0, omega);
  EXPECT_EQ(life.phase(), LifecyclePhase::Collecting);
  EXPECT_FALSE(life.is_initialized());
  EXPECT_EQ(life.processor().diagnostics().successful_predictions, 0u);
  EXPECT_EQ(life.processor().diagnostics().accepted_attitude, 0u);
  EXPECT_GT(life.collector().attitude_size(), 10u);
  std::cout << "NAM_A2A6B2B3B_PREACT_ATT_N=" << life.collector().attitude_size()
            << std::endl;
}

TEST(NamNavigationLifecycle, HistoricalActivateWhenReady)
{
  auto cfg = hist_cfg(false, 0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 8000 * kMs;
  const arma::vec::fixed<3> p0({100, -50, 20});
  const arma::vec::fixed<3> v0({1.5, -0.75, 0.25});
  const arma::vec::fixed<3> omega({0.05, -0.02, 0.1});
  feed_xyz_history(life, t0, p0, v0, omega, 25, 15);
  life.flush();  // explicit complete-batch (activation does not flush)

  const auto act = life.request_activation();
  ASSERT_EQ(act.status, ActivationRequestStatus::InitializedNow);
  EXPECT_TRUE(life.is_initialized());
  EXPECT_EQ(life.initialization_timestamp(), t0);
  EXPECT_EQ(life.estimator_timestamp(), t0);

  const double ae = att_err(life.state().quaternion(), q_at(0.0, omega));
  const double pe = arma::norm(life.state().position_world() - p0);
  const double ve = arma::norm(life.state().velocity_world() - v0);
  EXPECT_LT(ae, 1e-9);
  EXPECT_LT(pe, 1e-9);
  EXPECT_LT(ve, 1e-9);
  EXPECT_LT(arma::norm(life.state().omega_body()), 1e-15);
  std::cout << "NAM_A2A6B2B3B_HIST_AE=" << ae << " PE=" << pe << " VE=" << ve
            << std::endl;
}

TEST(NamNavigationLifecycle, PendingThenReady)
{
  auto cfg = hist_cfg(false, 0);
  cfg.historical_position.Initialization_position_history_min_samples = 8;
  cfg.historical_attitude.Initialization_attitude_history_min_samples = 8;
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 6000 * kMs;
  const arma::vec::fixed<3> p0({1, 2, 3});
  const arma::vec::fixed<3> v0({0.5, 0, 0});
  const arma::vec::fixed<3> omega({0, 0, 0});

  // Start collecting early samples forward in time (insufficient count).
  std::uint64_t ia = 0, ip = 0;
  for (int i = 0; i < 3; ++i) {
    const Timestamp t = t0 - 1500 * kMs + i * 100 * kMs;
    double age = 0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, t, age));
    life.submit(make_att(t, ++ia, q_at(-age, omega)));
    life.submit(make_xyz(t, ++ip, p_at(p0, v0, -age)));
  }
  auto act = life.request_activation();
  EXPECT_EQ(act.status, ActivationRequestStatus::AcceptedPending);
  EXPECT_EQ(life.phase(), LifecyclePhase::ActivationPending);
  EXPECT_FALSE(life.is_initialized());

  // Continue forward until t0 with enough samples.
  for (int i = 3; i < 20; ++i) {
    const Timestamp t = t0 - 1500 * kMs + i * 100 * kMs;
    if (t > t0) {
      break;
    }
    double age = 0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, t, age));
    life.submit(make_att(t, ++ia, q_at(-age, omega)));
    life.submit(make_xyz(t, ++ip, p_at(p0, v0, -age)));
  }
  life.submit(make_att(t0, ++ia, q_at(0, omega)));
  life.submit(make_xyz(t0, ++ip, p0));
  life.flush();
  EXPECT_TRUE(life.is_initialized());
  EXPECT_EQ(life.phase(), LifecyclePhase::Initialized);
}

TEST(NamNavigationLifecycle, XyAltitudePathAndVelocityAiding)
{
  auto cfg = hist_cfg(true, 1);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 7000 * kMs;
  const arma::vec::fixed<3> p0({5, -3, 8});
  const arma::vec::fixed<3> v0({0.8, -0.4, 0.3});
  const arma::vec::fixed<3> omega({0, 0.05, 0});
  const arma::vec::fixed<3> fake_v({9, 9, 9});

  struct Item
  {
    Timestamp t;
    int kind;  // 0 att, 1 xy, 2 alt, 3 vel
  };
  std::vector<Item> items;
  for (int i = 0; i < 20; ++i) {
    items.push_back({t0 - (19 - i) * 50 * kMs, 0});
  }
  for (int i = 0; i < 12; ++i) {
    items.push_back({t0 - (11 - i) * 100 * kMs, 1});
  }
  for (int i = 0; i < 15; ++i) {
    items.push_back({t0 - (14 - i) * 80 * kMs, 2});
  }
  items.push_back({t0 - 40 * kMs, 3});
  std::sort(items.begin(), items.end(), [](const Item & a, const Item & b) {
    if (a.t != b.t) {
      return a.t < b.t;
    }
    return a.kind < b.kind;
  });
  std::uint64_t ia = 0, ix = 0, iz = 0, iv = 0;
  for (const auto & it : items) {
    double age = 0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, it.t, age));
    if (it.kind == 0) {
      life.submit(make_att(it.t, ++ia, q_at(-age, omega)));
    } else if (it.kind == 1) {
      const auto p = p_at(p0, v0, -age);
      life.submit(make_xy(it.t, ++ix, p(0), p(1)));
    } else if (it.kind == 2) {
      life.submit(make_alt(it.t, ++iz, p_at(p0, v0, -age)(2)));
    } else {
      life.submit(make_vel(it.t, ++iv, fake_v));
    }
  }
  life.flush();

  ASSERT_EQ(
    life.request_activation().status, ActivationRequestStatus::InitializedNow);
  const double ve = arma::norm(life.state().velocity_world() - v0);
  EXPECT_LT(ve, 1e-9);
  EXPECT_GT(arma::norm(life.state().velocity_world() - fake_v), 1.0);
  std::cout << "NAM_A2A6B2B3B_SPLIT_VE=" << ve << std::endl;
}

TEST(NamNavigationLifecycle, InstantaneousMode)
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.lifecycle.Initialization_mode = 0;
  c.lifecycle.Position_initialization_mode = 0;
  c.lifecycle.Initialization_sync_tolerance_ms = 50.0;
  c.measurement_buffering.Measurement_reorder_window_ms = 50.0;
  c.historical_attitude.Initialization_attitude_history_min_samples = 2;
  c.historical_attitude.Initialization_attitude_history_min_span_s = 0.01;
  c.historical_position.Initialization_position_history_min_samples = 2;
  c.historical_position.Initialization_position_history_min_span_s = 0.01;
  c.estimator_cycle.Estimator_cycle_enable = false;
  NavigationLifecycle life(c);
  const Timestamp t0 = 3000 * kMs;
  const arma::vec::fixed<4> q = quat_identity();
  const arma::vec::fixed<3> p({7, 8, 9});
  // Minimal history so collector has latest at t0 (instantaneous uses latest)
  life.submit(make_att(t0 - 20 * kMs, 1, q));
  life.submit(make_xyz(t0 - 20 * kMs, 1, p));
  life.submit(make_att(t0, 2, q));
  life.submit(make_xyz(t0, 2, p));
  life.flush();
  ASSERT_EQ(
    life.request_activation().status, ActivationRequestStatus::InitializedNow);
  EXPECT_LT(arma::norm(life.state().position_world() - p), 1e-12);
  EXPECT_LT(arma::norm(life.state().velocity_world()), 1e-15);
  // Historical sigma should not apply — check P_vv uses unobserved
  const double pvv = life.covariance()(10, 10);
  const double expect =
    c.initialization.Sigma_init_v_unobserved * c.initialization.Sigma_init_v_unobserved;
  EXPECT_NEAR(pvv, expect, 1e-12);
  std::cout << "NAM_A2A6B2B3B_INST_PVV=" << pvv << std::endl;
}

TEST(NamNavigationLifecycle, InitBoundaryAndFirstPredict)
{
  auto cfg = hist_cfg(false, 0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 9000 * kMs;
  const arma::vec::fixed<3> p0({0, 0, 1});
  const arma::vec::fixed<3> v0({1, 0, 0});
  const arma::vec::fixed<3> omega({0, 0, 0});
  feed_xyz_history(life, t0, p0, v0, omega);
  life.flush();
  ASSERT_EQ(
    life.request_activation().status, ActivationRequestStatus::InitializedNow);

  const auto P0 = life.covariance();
  // An observation at t0 can never reach the processor after init: the buffer
  // watermark is already >= t0, so it is rejected as Late upstream.
  const auto at_t0 = life.submit(make_xyz(t0, 999, p0));
  EXPECT_EQ(at_t0.status, nam::LifecycleSubmitStatus::BufferRejected);
  EXPECT_EQ(at_t0.buffer_status, nam::BufferAdmitStatus::Late);
  life.flush();
  EXPECT_EQ(life.processor().diagnostics().successful_predictions, 0u);

  const Timestamp t1 = t0 + 100 * kMs;
  life.submit(make_xyz(t1, 1000, p_at(p0, v0, 0.1)));
  // Advance watermark past t1 so it releases.
  life.advance_watermark(t1 + 100 * kMs);
  EXPECT_EQ(life.estimator_timestamp(), t1);
  EXPECT_GE(life.processor().diagnostics().successful_predictions, 1u);
  EXPECT_GT(arma::abs(life.covariance() - P0).max(), 0.0);
  std::cout << "NAM_A2A6B2B3B_FIRST_DT≈0.1 preds="
            << life.processor().diagnostics().successful_predictions
            << std::endl;
}

// Activation requested BEFORE history exists: init commits inside a released
// batch, and batch members at or before t0 are excluded from the processor.
TEST(NamNavigationLifecycle, ActivationFirstThenHistoryExcludesBatchAtOrBeforeT0)
{
  auto cfg = hist_cfg(false, 0);
  NavigationLifecycle life(cfg);
  ASSERT_EQ(
    life.request_activation().status, ActivationRequestStatus::AcceptedPending);
  const Timestamp t0 = 9000 * kMs;
  feed_xyz_history(
    life, t0, arma::vec::fixed<3>({0, 0, 1}), arma::vec::fixed<3>({1, 0, 0}),
    arma::vec::fixed<3>({0, 0, 0}));
  life.flush();
  ASSERT_TRUE(life.is_initialized());
  EXPECT_GE(life.diagnostics().excluded_at_init_boundary, 1u);
  std::cout << "NAM_A2A6C_ACT_FIRST_EXCLUDED="
            << life.diagnostics().excluded_at_init_boundary << std::endl;
}

TEST(NamNavigationLifecycle, AttitudeScheduleAndPathExclusivity)
{
  auto cfg = hist_cfg(false, 0);  // XYZ path active
  cfg.attitude_scheduling.attitude_update_frequency_hz = 50.0;
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 4000 * kMs;
  const arma::vec::fixed<3> p0({2, 2, 2});
  const arma::vec::fixed<3> v0({0, 0, 0});
  const arma::vec::fixed<3> omega({0, 0, 0});
  feed_xyz_history(life, t0, p0, v0, omega);
  life.flush();
  ASSERT_EQ(
    life.request_activation().status, ActivationRequestStatus::InitializedNow);

  std::uint64_t n_att = 0;
  for (int i = 1; i <= 25; ++i) {
    const Timestamp t = t0 + i * 8 * kMs;  // 125 Hz
    life.submit(make_att(t, 1000 + static_cast<std::uint64_t>(i), quat_identity()));
    ++n_att;
  }
  life.advance_watermark(t0 + 400 * kMs);
  const auto & d = life.processor().diagnostics();
  EXPECT_GT(d.accepted_attitude, 0u);
  EXPECT_LT(d.accepted_attitude, n_att);
  EXPECT_GT(d.rate_limited_attitude, 0u);

  // Inactive XY should not predict
  const auto preds_before = d.successful_predictions;
  life.submit(make_xy(t0 + 500 * kMs, 50, 1.0, 2.0));
  life.advance_watermark(t0 + 600 * kMs);
  EXPECT_GE(life.diagnostics().inactive_path_skipped, 1u);
  EXPECT_EQ(
    life.processor().diagnostics().successful_predictions, preds_before);
  std::cout << "NAM_A2A6B2B3B_ATT_ACC=" << d.accepted_attitude
            << " RATE_LIM=" << d.rate_limited_attitude << std::endl;
}

TEST(NamNavigationLifecycle, RepeatedActivationAndFlush)
{
  auto cfg = hist_cfg(false, 0);
  NavigationLifecycle life(cfg);
  EXPECT_EQ(
    life.request_activation().status, ActivationRequestStatus::AcceptedPending);
  EXPECT_EQ(
    life.request_activation().status, ActivationRequestStatus::AcceptedPending);

  const Timestamp t0 = 5500 * kMs;
  feed_xyz_history(
    life, t0, arma::vec::fixed<3>({1, 1, 1}), arma::vec::fixed<3>({0.2, 0, 0}),
    arma::vec::fixed<3>({0, 0, 0}));
  life.flush();  // activation already pending; flush completes finalized epoch
  EXPECT_TRUE(life.is_initialized());
  EXPECT_EQ(
    life.request_activation().status,
    ActivationRequestStatus::AlreadyInitialized);

  // Empty flush after idle should not invent predictions.
  const auto preds = life.processor().diagnostics().successful_predictions;
  life.advance_watermark(life.buffer().watermark());  // no-op advance
  EXPECT_EQ(life.processor().diagnostics().successful_predictions, preds);
}

TEST(NamNavigationLifecycle, AsyncVsChronological)
{
  const Timestamp t0 = 10000 * kMs;
  const arma::vec::fixed<3> p0({3, -1, 4});
  const arma::vec::fixed<3> v0({0.3, 0.1, -0.05});
  const arma::vec::fixed<3> omega({0, 0, 0.08});

  auto make_cfg = []() {
    auto c = hist_cfg(false, 0);
    // Cover full history span for reverse-order admission.
    c.measurement_buffering.Measurement_reorder_window_ms = 2500.0;
    return c;
  };

  NavigationLifecycle chron(make_cfg());
  feed_xyz_history(chron, t0, p0, v0, omega, 20, 12);
  chron.flush();
  ASSERT_EQ(
    chron.request_activation().status, ActivationRequestStatus::InitializedNow);

  NavigationLifecycle async_life(make_cfg());
  std::vector<TimestampedNavigationMeasurement> batch;
  std::uint64_t ia = 0, ip = 0;
  struct Item
  {
    Timestamp t;
    int kind;
  };
  std::vector<Item> items;
  for (int i = 0; i < 20; ++i) {
    items.push_back({t0 - (19 - i) * 50 * kMs, 0});
  }
  for (int i = 0; i < 12; ++i) {
    items.push_back({t0 - (11 - i) * 100 * kMs, 1});
  }
  for (const auto & it : items) {
    double age = 0;
    ASSERT_TRUE(timestamp_delta_seconds(t0, it.t, age));
    if (it.kind == 0) {
      batch.push_back(make_att(it.t, ++ia, q_at(-age, omega)));
    } else {
      batch.push_back(make_xyz(it.t, ++ip, p_at(p0, v0, -age)));
    }
  }

  // Reverse insert (async disorder); reorder window covers span.
  for (auto it = batch.rbegin(); it != batch.rend(); ++it) {
    async_life.submit(*it);
  }
  async_life.flush();
  if (!async_life.is_initialized()) {
    ASSERT_EQ(
      async_life.request_activation().status,
      ActivationRequestStatus::InitializedNow);
  }

  const double dq = att_err(
    chron.state().quaternion(), async_life.state().quaternion());
  const double dp =
    arma::norm(chron.state().position_world() - async_life.state().position_world());
  const double dv =
    arma::norm(chron.state().velocity_world() - async_life.state().velocity_world());
  EXPECT_LT(dq, 1e-9);
  EXPECT_LT(dp, 1e-9);
  EXPECT_LT(dv, 1e-9);
  EXPECT_EQ(chron.initialization_timestamp(), async_life.initialization_timestamp());
  std::cout << "NAM_A2A6B2B3B_ASYNC_DQ=" << dq << " DP=" << dp << " DV=" << dv
            << std::endl;

  // NAM-A2a.6c temporal equivalence: initial covariance, then identical
  // post-init chronological streams through both lifecycles → final state/P.
  const double init_cov_diff =
    arma::abs(chron.covariance() - async_life.covariance()).max();
  EXPECT_LT(init_cov_diff, 1e-9);

  std::uint64_t ia2 = 1000, ip2 = 1000;
  for (int k = 1; k <= 20; ++k) {
    const Timestamp t = t0 + k * 50 * kMs;
    const double tau = 0.05 * k;
    const auto ma = make_att(t, ++ia2, q_at(tau, omega));
    chron.submit(ma);
    async_life.submit(ma);
    if (k % 2 == 0) {
      const auto mp = make_xyz(t, ++ip2, p_at(p0, v0, tau));
      chron.submit(mp);
      async_life.submit(mp);
    }
  }
  chron.flush();
  async_life.flush();
  const double final_cov_diff =
    arma::abs(chron.covariance() - async_life.covariance()).max();
  const double final_state_diff =
    arma::abs(chron.state().x - async_life.state().x).max();
  EXPECT_LT(final_cov_diff, 1e-9);
  EXPECT_LT(final_state_diff, 1e-9);
  EXPECT_EQ(chron.estimator_timestamp(), async_life.estimator_timestamp());
  std::cout << "NAM_A2A6C_TEMPORAL_INIT_COV_MAXABS=" << init_cov_diff << std::endl;
  std::cout << "NAM_A2A6C_TEMPORAL_FINAL_COV_MAXABS=" << final_cov_diff
            << std::endl;
  std::cout << "NAM_A2A6C_TEMPORAL_FINAL_STATE_MAXABS=" << final_state_diff
            << std::endl;
}

// NAM-A2a.6c: activation must not flush pending epochs inside the reorder window.
TEST(NamNavigationLifecycle, NoImplicitActivationFlush)
{
  auto cfg = hist_cfg(false, 0);
  cfg.measurement_buffering.Measurement_reorder_window_ms = 100.0;
  cfg.historical_attitude.Initialization_attitude_history_min_samples = 5;
  cfg.historical_attitude.Initialization_attitude_history_min_span_s = 0.2;
  cfg.historical_position.Initialization_position_history_min_samples = 5;
  cfg.historical_position.Initialization_position_history_min_span_s = 0.3;
  NavigationLifecycle life(cfg);

  const Timestamp t_ref = 20000 * kMs;
  const arma::vec::fixed<3> p0({1, 2, 3});
  const arma::vec::fixed<3> v0({0.5, 0, 0});
  const arma::vec::fixed<3> omega({0, 0, 0});

  // History ending at t_ref - 50 ms (finalized after later arrivals).
  std::uint64_t ia = 0, ip = 0;
  for (int i = 0; i < 12; ++i) {
    const Timestamp t = t_ref - 800 * kMs + i * 60 * kMs;
    double age = 0;
    ASSERT_TRUE(timestamp_delta_seconds(t_ref, t, age));
    life.submit(make_att(t, ++ia, q_at(-age, omega)));
    life.submit(make_xyz(t, ++ip, p_at(p0, v0, -age)));
  }

  // Pending observation newer than current frontier, still inside reorder window
  // relative to a later arrival that has not yet been submitted.
  const Timestamp t_pending = t_ref - 20 * kMs;
  life.submit(make_att(t_pending, ++ia, q_at(-0.02, omega)));
  life.submit(make_xyz(t_pending, ++ip, p_at(p0, v0, -0.02)));

  const std::size_t pending_before = life.buffer().pending_size();
  EXPECT_GT(pending_before, 0u);

  // Activation must NOT finalize the pending epoch. It may still initialize at
  // the already-finalized frontier (watermark = latest - window) from history
  // that was released earlier; that t0 must lie strictly before the pending epoch.
  const auto act = life.request_activation();
  EXPECT_TRUE(
    act.status == ActivationRequestStatus::AcceptedPending ||
    act.status == ActivationRequestStatus::InitializedNow);
  if (life.is_initialized()) {
    EXPECT_LE(life.initialization_timestamp(), life.buffer().watermark());
    EXPECT_LT(life.initialization_timestamp(), t_pending);
  }
  EXPECT_EQ(life.buffer().pending_size(), pending_before);
  EXPECT_LT(life.buffer().watermark(), t_pending);

  // Delayed admissible observation within reorder window of latest pending.
  const Timestamp t_late = t_pending - 30 * kMs;  // older than pending, newer than frontier
  const auto sub = life.submit(make_xyz(t_late, ++ip, p_at(p0, v0, -0.05)));
  EXPECT_NE(sub.buffer_status, nam::BufferAdmitStatus::Late)
    << "delayed admissible observation must not be Late due to activation flush";

  // Explicit flush finalizes and may initialize.
  life.flush();
  if (!life.is_initialized()) {
    EXPECT_EQ(
      life.request_activation().status,
      ActivationRequestStatus::InitializedNow);
  }
  EXPECT_TRUE(life.is_initialized());
  // The pending (previously unfinalized) epoch is processed after t0.
  EXPECT_GE(life.estimator_timestamp(), t_pending);
  std::cout << "NAM_A2A6C_NO_IMPLICIT_FLUSH pending_before=" << pending_before
            << " init_t0=" << life.initialization_timestamp() << std::endl;
}

TEST(NamNavigationLifecycle, MovingVehicleHistoricalVsInstantaneous)
{
  const Timestamp t0 = 12000 * kMs;
  const arma::vec::fixed<3> p0({50, -20, 15});
  const arma::vec::fixed<3> v0({2.0, -1.0, 0.5});
  const arma::vec::fixed<3> omega({0.02, -0.01, 0.15});

  auto cfg_h = hist_cfg(false, 0);
  NavigationLifecycle hist(cfg_h);
  feed_xyz_history(hist, t0, p0, v0, omega, 30, 20);
  hist.flush();
  ASSERT_EQ(
    hist.request_activation().status, ActivationRequestStatus::InitializedNow);

  NamConfig cfg_i = NamConfig::ShippedDefaults();
  cfg_i.lifecycle.Initialization_mode = 0;
  cfg_i.lifecycle.Position_initialization_mode = 0;
  cfg_i.lifecycle.Initialization_sync_tolerance_ms = 40.0;
  cfg_i.measurement_buffering.Measurement_reorder_window_ms = 50.0;
  cfg_i.historical_attitude.Initialization_attitude_history_min_samples = 2;
  cfg_i.historical_attitude.Initialization_attitude_history_min_span_s = 0.01;
  cfg_i.historical_position.Initialization_position_history_min_samples = 2;
  cfg_i.historical_position.Initialization_position_history_min_span_s = 0.01;
  cfg_i.estimator_cycle.Estimator_cycle_enable = false;
  NavigationLifecycle inst(cfg_i);
  inst.submit(make_att(t0 - 10 * kMs, 1, q_at(-0.01, omega)));
  inst.submit(make_xyz(t0 - 10 * kMs, 1, p_at(p0, v0, -0.01)));
  inst.submit(make_att(t0, 2, q_at(0, omega)));
  inst.submit(make_xyz(t0, 2, p0));
  inst.flush();
  ASSERT_EQ(
    inst.request_activation().status, ActivationRequestStatus::InitializedNow);

  const double hist_ve = arma::norm(hist.state().velocity_world() - v0);
  const double inst_ve = arma::norm(inst.state().velocity_world());  // unobserved 0
  EXPECT_LT(hist_ve, 1e-9);
  EXPECT_LT(inst_ve, 1e-15);
  std::cout << "NAM_A2A6B2B3B_MOVE_HIST_VE=" << hist_ve
            << " INST_VE=" << inst_ve
            << " HIST_PE=" << arma::norm(hist.state().position_world() - p0)
            << std::endl;
}
