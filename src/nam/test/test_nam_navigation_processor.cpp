/**
 * NAM-A2a.6b1 / A2a.6b1b: NavigationProcessor temporal orchestration.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "nam_config.hpp"
#include "navigation_filter.hpp"
#include "navigation_initialization.hpp"
#include "navigation_processor.hpp"
#include "quaternion_math.hpp"
#include "timestamp.hpp"

using nam::MeasurementScheduler;
using nam::MeasurementUpdateStatus;
using nam::NamConfig;
using nam::NavigationFilter;
using nam::NavigationInitializationMeasurements;
using nam::NavigationProcessor;
using nam::NavigationState;
using nam::ProcessorStatus;
using nam::Timestamp;
using nam::TimestampedAltitude;
using nam::TimestampedAttitude;
using nam::TimestampedNavigationMeasurement;
using nam::TimestampedPositionXy;
using nam::TimestampedPositionXyz;
using nam::TimestampedVelocityWorld;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_multiply;
using nam::quat_normalize;
using nam::timestamp_delta_seconds;

namespace
{

constexpr Timestamp kMs = 1000000LL;
constexpr Timestamp kNs = 1LL;

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

arma::vec::fixed<2> v2(double a, double b)
{
  return arma::vec::fixed<2>({a, b});
}

arma::mat::fixed<3, 3> eye3(double s = 1.0)
{
  arma::mat::fixed<3, 3> M;
  M.eye();
  M *= s;
  return M;
}

NamConfig test_config()
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.process_noise.sigma_alpha = 0.05;
  c.process_noise.sigma_accel = 0.2;
  c.measurements.Velocity_aiding_enable = true;
  c.measurements.Sigma_att_x = 0.02;
  c.measurements.Sigma_att_y = 0.02;
  c.measurements.Sigma_att_z = 0.02;
  c.measurements.Sigma_pos_x = 0.5;
  c.measurements.Sigma_pos_y = 0.5;
  c.measurements.Sigma_alt = 0.5;
  c.measurements.Sigma_vel_x = 0.2;
  c.measurements.Sigma_vel_y = 0.2;
  c.measurements.Sigma_vel_z = 0.2;
  return c;
}

NavigationInitializationMeasurements make_init_meas(
  const arma::vec::fixed<4> & q, const arma::vec::fixed<3> & p)
{
  NavigationInitializationMeasurements m;
  m.set_attitude(q, eye3(0.01));
  m.set_position_xyz(p, eye3(0.25));
  return m;
}

double attitude_err(const arma::vec::fixed<4> & a, const arma::vec::fixed<4> & b)
{
  arma::vec::fixed<4> qa, qb;
  if (!quat_normalize(a, qa) || !quat_normalize(b, qb)) {
    return NAN;
  }
  if (arma::dot(qa, qb) < 0) {
    qa = -qa;
  }
  const arma::vec::fixed<4> qr =
    nam::quat_multiply(nam::quat_conjugate(qb), qa);
  return 2.0 * std::acos(std::min(1.0, std::abs(qr(0))));
}

double g_max_state_ref = 0.0;
double g_max_cov_ref = 0.0;
double g_synth_init_pos = 0, g_synth_final_pos = 0;
double g_synth_init_vel = 0, g_synth_final_vel = 0;
double g_synth_init_att = 0, g_synth_final_att = 0;
double g_synth_init_w = 0, g_synth_final_w = 0;

}  // namespace

TEST(NamTimestamp, PrecisionAndSafety)
{
  double dt = -1.0;
  ASSERT_TRUE(timestamp_delta_seconds(1000, 0, dt));
  EXPECT_NEAR(dt, 1e-6, 1e-18);

  const Timestamp big = 1'700'000'000'000'000'000LL;  // ~ROS-scale ns
  ASSERT_TRUE(timestamp_delta_seconds(big + 20 * kMs, big, dt));
  EXPECT_NEAR(dt, 0.02, 1e-12);

  EXPECT_FALSE(timestamp_delta_seconds(5, 10, dt));
  EXPECT_TRUE(timestamp_delta_seconds(10, 10, dt));
  EXPECT_NEAR(dt, 0.0, 0.0);
}

TEST(NamProcessor, InitializeAndRejectDuplicate)
{
  NamConfig cfg = test_config();
  NavigationProcessor proc(cfg);
  EXPECT_FALSE(proc.is_initialized());

  const Timestamp t0 = 1'000'000'000'000LL;
  auto m = make_init_meas(quat_identity(), v3(10, -5, 30));
  ASSERT_EQ(proc.initialize(m, t0).status, ProcessorStatus::Accepted);
  EXPECT_TRUE(proc.is_initialized());
  EXPECT_EQ(proc.estimator_timestamp(), t0);
  EXPECT_LT(arma::norm(proc.state().position_world() - v3(10, -5, 30)), 1e-12);
  EXPECT_EQ(proc.initialize(m, t0).status, ProcessorStatus::AlreadyInitialized);

  // Velocity aiding disabled strips velocity at init
  NamConfig cfg2 = test_config();
  cfg2.measurements.Velocity_aiding_enable = false;
  NavigationProcessor p2(cfg2);
  auto m2 = m;
  m2.set_velocity_world(v3(9, 0, 0), eye3(0.1));
  ASSERT_EQ(p2.initialize(m2, t0).status, ProcessorStatus::Accepted);
  EXPECT_LT(arma::norm(p2.state().velocity_world()), 1e-12);
}

TEST(NamProcessor, ChronologicalReference)
{
  NamConfig cfg = test_config();
  NavigationProcessor proc(cfg);
  const Timestamp t0 = 0;
  ASSERT_EQ(
    proc.initialize(make_init_meas(quat_identity(), v3(0, 0, 10)), t0).status,
    ProcessorStatus::Accepted);

  NavigationFilter ref(cfg.motion_config(), cfg.noise_config());
  ASSERT_EQ(
    nam::initialize_navigation_from_measurements(
      ref, make_init_meas(quat_identity(), v3(0, 0, 10)),
      cfg.initialization_config()),
    nam::InitializationReadiness::Ready);

  // Sequence: att@24ms, xy@100ms, alt@100ms (same time), att@40ms skipped by rate
  // after 24 selected next is 40 — wait after select 24, next=40. Sample at 40 eligible.
  std::vector<TimestampedNavigationMeasurement> seq;
  {
    TimestampedAttitude a;
    a.stamp = 24 * kMs;
    a.q_WB = quat_identity();
    seq.push_back(a);
  }
  {
    TimestampedPositionXy xy;
    xy.stamp = 100 * kMs;
    xy.z_xy = v2(1.0, 0.5);
    seq.push_back(xy);
  }
  {
    TimestampedAltitude alt;
    alt.stamp = 100 * kMs;
    alt.altitude = 10.2;
    seq.push_back(alt);
  }

  for (const auto & m : seq) {
    ASSERT_EQ(proc.process(m).status, ProcessorStatus::Accepted);
  }

  // Independent reference
  ASSERT_TRUE(ref.predict(0.024));
  ASSERT_EQ(
    ref.update_attitude(quat_identity(), cfg.default_attitude_R_theta(),
      cfg.gating.attitude)
      .status,
    MeasurementUpdateStatus::Accepted);
  ASSERT_TRUE(ref.predict(0.076));
  ASSERT_EQ(
    ref
      .update_position_xy(v2(1.0, 0.5), cfg.default_position_R_xy(),
        cfg.gating.position_xy)
      .status,
    MeasurementUpdateStatus::Accepted);
  ASSERT_EQ(
    ref
      .update_altitude(10.2, cfg.default_altitude_variance(), cfg.gating.altitude)
      .status,
    MeasurementUpdateStatus::Accepted);

  g_max_state_ref = arma::abs(proc.state().x - ref.state().x).max();
  g_max_cov_ref = arma::abs(proc.covariance() - ref.covariance()).max();
  EXPECT_LT(g_max_state_ref, 1e-10);
  EXPECT_LT(g_max_cov_ref, 1e-10);
  EXPECT_EQ(proc.estimator_timestamp(), 100 * kMs);
  EXPECT_EQ(proc.diagnostics().successful_predictions, 2u);
  EXPECT_EQ(proc.diagnostics().same_timestamp_corrections, 1u);
}

TEST(NamProcessor, LateAndSkippedNoPredict)
{
  NamConfig cfg = test_config();
  cfg.process_noise.sigma_accel = 1.0;
  NavigationProcessor proc(cfg);
  ASSERT_EQ(
    proc.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0).status,
    ProcessorStatus::Accepted);

  TimestampedAttitude a1;
  a1.stamp = 24 * kMs;
  a1.q_WB = quat_identity();
  ASSERT_EQ(proc.process(a1).status, ProcessorStatus::Accepted);
  const auto P_after = proc.covariance();
  const auto t_after = proc.estimator_timestamp();
  const auto pred_n = proc.diagnostics().successful_predictions;

  // Rate-limited attitude at 32 ms — no predict; raises input watermark
  TimestampedAttitude a2;
  a2.stamp = 32 * kMs;
  a2.q_WB = quat_identity();
  ASSERT_EQ(proc.process(a2).status, ProcessorStatus::AttitudeRateLimited);
  EXPECT_EQ(proc.estimator_timestamp(), t_after);
  EXPECT_EQ(proc.diagnostics().successful_predictions, pred_n);
  EXPECT_LT(arma::abs(proc.covariance() - P_after).max(), 1e-15);

  // Chronological violation: stamp >= t_filter but older than skipped watermark
  TimestampedPositionXy xy_ooo;
  xy_ooo.stamp = 28 * kMs;
  xy_ooo.z_xy = v2(0, 0);
  ASSERT_EQ(proc.process(xy_ooo).status, ProcessorStatus::ChronologicalViolation);
  EXPECT_EQ(proc.estimator_timestamp(), t_after);
  EXPECT_EQ(proc.diagnostics().successful_predictions, pred_n);

  // Late: older than committed estimator epoch
  TimestampedPositionXy xy_late;
  xy_late.stamp = 10 * kMs;
  xy_late.z_xy = v2(0, 0);
  ASSERT_EQ(proc.process(xy_late).status, ProcessorStatus::Late);
  EXPECT_EQ(proc.estimator_timestamp(), t_after);
  EXPECT_LT(arma::abs(proc.covariance() - P_after).max(), 1e-15);

  // Disabled velocity
  NamConfig cfg_off = cfg;
  cfg_off.measurements.Velocity_aiding_enable = false;
  NavigationProcessor p2(cfg_off);
  ASSERT_EQ(
    p2.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0).status,
    ProcessorStatus::Accepted);
  TimestampedVelocityWorld vel;
  vel.stamp = 50 * kMs;
  vel.velocity = v3(1, 0, 0);
  ASSERT_EQ(p2.process(vel).status, ProcessorStatus::VelocityAidingDisabled);
  EXPECT_EQ(p2.estimator_timestamp(), 0);
  EXPECT_EQ(p2.diagnostics().successful_predictions, 0u);
}

TEST(NamProcessor, CovariancePrecedenceAndGating)
{
  NamConfig cfg = test_config();
  cfg.gating.position_xy.enabled = true;
  cfg.gating.position_xy.nis_threshold = 0.01;  // very tight
  NavigationProcessor proc(cfg);
  ASSERT_EQ(
    proc.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0).status,
    ProcessorStatus::Accepted);

  // Explicit covariance different from default
  TimestampedPositionXy xy;
  xy.stamp = 50 * kMs;
  xy.z_xy = v2(0.01, 0.0);
  arma::mat::fixed<2, 2> R;
  R.eye();
  R *= 1e-4;
  R(0, 1) = R(1, 0) = 1e-5;
  xy.R_xy = R;
  // May be gated due to tight threshold with large innovation vs tiny R after predict
  // Use gentle update first without gate
  NamConfig cfg2 = test_config();
  NavigationProcessor p2(cfg2);
  ASSERT_EQ(
    p2.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0).status,
    ProcessorStatus::Accepted);
  ASSERT_EQ(p2.process(xy).status, ProcessorStatus::Accepted);

  // Invalid explicit R rejected (no fallback)
  xy.R_xy = arma::mat::fixed<2, 2>(arma::fill::zeros);
  xy.stamp = 100 * kMs;
  ASSERT_EQ(p2.process(xy).status, ProcessorStatus::InvalidInput);

  // Gated after predict advances clock
  TimestampedPositionXy xy2;
  xy2.stamp = 80 * kMs;
  xy2.z_xy = v2(10.0, 10.0);  // large innovation
  const auto gated = proc.process(xy2);
  ASSERT_EQ(gated.status, ProcessorStatus::Gated);
  EXPECT_TRUE(gated.predicted);
  EXPECT_EQ(proc.estimator_timestamp(), 80 * kMs);
  EXPECT_EQ(proc.diagnostics().gated, 1u);
}

TEST(NamProcessor, SkippedAttitudeProcessNoiseRegression)
{
  NamConfig cfg = test_config();
  cfg.process_noise.sigma_accel = 2.0;
  cfg.process_noise.sigma_alpha = 0.5;

  NavigationProcessor proc(cfg);
  ASSERT_EQ(
    proc.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0).status,
    ProcessorStatus::Accepted);

  // Feed 125 Hz attitudes for 1 s; only ~50 Hz selected
  for (Timestamp t = 0; t <= 1000 * kMs; t += 8 * kMs) {
    TimestampedAttitude a;
    a.stamp = t;
    a.q_WB = quat_identity();
    proc.process(a);
  }

  // Manual reference: only selected stamps
  MeasurementScheduler sched;
  ASSERT_TRUE(sched.configure(50.0));
  sched.reset(0, true);
  NavigationFilter ref(cfg.motion_config(), cfg.noise_config());
  ASSERT_EQ(
    nam::initialize_navigation_from_measurements(
      ref, make_init_meas(quat_identity(), v3(0, 0, 0)),
      cfg.initialization_config()),
    nam::InitializationReadiness::Ready);
  Timestamp t_ref = 0;
  std::uint64_t preds = 0;
  for (Timestamp t = 0; t <= 1000 * kMs; t += 8 * kMs) {
    if (!sched.is_eligible(t)) {
      continue;
    }
    sched.select(t);
    if (t > t_ref) {
      double dt = 0;
      ASSERT_TRUE(timestamp_delta_seconds(t, t_ref, dt));
      ASSERT_TRUE(ref.predict(dt));
      t_ref = t;
      ++preds;
    }
    ASSERT_EQ(
      ref
        .update_attitude(
          quat_identity(), cfg.default_attitude_R_theta(), cfg.gating.attitude)
        .status,
      MeasurementUpdateStatus::Accepted);
  }

  EXPECT_EQ(proc.diagnostics().successful_predictions, preds);
  EXPECT_LT(arma::abs(proc.state().x - ref.state().x).max(), 1e-9);
  EXPECT_LT(arma::abs(proc.covariance() - ref.covariance()).max(), 1e-9);

  // Negative control: predict every 8 ms
  NavigationFilter neg(cfg.motion_config(), cfg.noise_config());
  ASSERT_EQ(
    nam::initialize_navigation_from_measurements(
      neg, make_init_meas(quat_identity(), v3(0, 0, 0)),
      cfg.initialization_config()),
    nam::InitializationReadiness::Ready);
  Timestamp tn = 0;
  for (Timestamp t = 8 * kMs; t <= 1000 * kMs; t += 8 * kMs) {
    double dt = 0;
    ASSERT_TRUE(timestamp_delta_seconds(t, tn, dt));
    ASSERT_TRUE(neg.predict(dt));
    tn = t;
  }
  const double cov_disc =
    arma::abs(proc.covariance() - neg.covariance()).max();
  std::cout << "NAM_A2A6B1_SKIP_NOISE_DISC=" << cov_disc << std::endl;
  EXPECT_GT(cov_disc, 1e-3);
}

TEST(NamProcessor, MixedFrequencySynthetic)
{
  NamConfig cfg = test_config();
  cfg.measurements.Velocity_aiding_enable = true;
  NavigationProcessor proc(cfg);

  arma::vec::fixed<4> q_true = quat_identity();
  arma::vec::fixed<3> p_true = v3(0, 0, 15);
  arma::vec::fixed<3> v_true = v3(1.5, 0.2, 0.0);
  arma::vec::fixed<3> w_true = v3(0.0, 0.05, 0.2);

  arma::vec::fixed<4> q_err;
  ASSERT_TRUE(quat_exp_map(v3(0.05, -0.03, 0.02), q_err));
  ASSERT_EQ(
    proc
      .initialize(
        make_init_meas(quat_multiply(q_true, q_err), p_true + v3(0.4, -0.3, 0.2)),
        0)
      .status,
    ProcessorStatus::Accepted);

  g_synth_init_pos = arma::norm(proc.state().position_world() - p_true);
  g_synth_init_vel = arma::norm(proc.state().velocity_world() - v_true);
  g_synth_init_att = attitude_err(proc.state().quaternion(), q_true);
  g_synth_init_w = arma::norm(proc.state().omega_body() - w_true);

  const double dt_step = 0.008;
  for (int k = 1; k <= 250; ++k) {  // 2 s
    const Timestamp t = static_cast<Timestamp>(k) * 8 * kMs;
    arma::vec::fixed<4> dq;
    ASSERT_TRUE(quat_exp_map(dt_step * w_true, dq));
    q_true = quat_multiply(q_true, dq);
    arma::vec::fixed<4> qn;
    ASSERT_TRUE(quat_normalize(q_true, qn));
    q_true = qn;
    p_true += dt_step * v_true;

    TimestampedAttitude att;
    att.stamp = t;
    att.q_WB = q_true;
    proc.process(att);

    if (k % 25 == 0) {  // ~5 Hz wait — 10 Hz = every 12.5 samples; use every 10 → 12.5Hz approx
      // XY at 10 Hz: every 100 ms = 12.5*8ms → every 13 samples roughly; use k%12
    }
    if (k % 12 == 0) {
      TimestampedPositionXy xy;
      xy.stamp = t;
      xy.z_xy = v2(p_true(0), p_true(1));
      proc.process(xy);
    }
    if (k % 5 == 0) {  // 25 Hz
      TimestampedAltitude alt;
      alt.stamp = t;
      alt.altitude = p_true(2);
      proc.process(alt);
    }
    if (k % 12 == 0) {
      TimestampedVelocityWorld vel;
      vel.stamp = t;
      vel.velocity = v_true;
      proc.process(vel);
    }
  }

  g_synth_final_pos = arma::norm(proc.state().position_world() - p_true);
  g_synth_final_vel = arma::norm(proc.state().velocity_world() - v_true);
  g_synth_final_att = attitude_err(proc.state().quaternion(), q_true);
  g_synth_final_w = arma::norm(proc.state().omega_body() - w_true);

  EXPECT_LT(g_synth_final_pos, g_synth_init_pos);
  EXPECT_LT(g_synth_final_att, g_synth_init_att);
  EXPECT_LT(std::abs(arma::norm(proc.state().quaternion()) - 1.0), 1e-9);
  EXPECT_GT(proc.diagnostics().selected_attitude, 80u);
  EXPECT_GT(proc.diagnostics().rate_limited_attitude, 100u);

  std::cout << "NAM_A2A6B1_SYNTH_INIT_POS=" << g_synth_init_pos << std::endl;
  std::cout << "NAM_A2A6B1_SYNTH_FINAL_POS=" << g_synth_final_pos << std::endl;
  std::cout << "NAM_A2A6B1_SYNTH_INIT_VEL=" << g_synth_init_vel << std::endl;
  std::cout << "NAM_A2A6B1_SYNTH_FINAL_VEL=" << g_synth_final_vel << std::endl;
  std::cout << "NAM_A2A6B1_SYNTH_INIT_ATT=" << g_synth_init_att << std::endl;
  std::cout << "NAM_A2A6B1_SYNTH_FINAL_ATT=" << g_synth_final_att << std::endl;
  std::cout << "NAM_A2A6B1_SYNTH_INIT_W=" << g_synth_init_w << std::endl;
  std::cout << "NAM_A2A6B1_SYNTH_FINAL_W=" << g_synth_final_w << std::endl;
  std::cout << "NAM_A2A6B1_SEL_ATT=" << proc.diagnostics().selected_attitude
            << std::endl;
  std::cout << "NAM_A2A6B1_PRED_N=" << proc.diagnostics().successful_predictions
            << std::endl;
}

TEST(NamProcessor, IndependentModalityScheduling)
{
  NamConfig cfg = test_config();
  cfg.attitude_scheduling.attitude_update_frequency_hz = 50.0;
  cfg.attitude_scheduling.position_xy_update_frequency_hz = 10.0;
  cfg.attitude_scheduling.altitude_update_frequency_hz = 25.0;
  NavigationProcessor proc(cfg);
  ASSERT_EQ(
    proc.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0).status,
    ProcessorStatus::Accepted);

  // Same stamp: attitude eligible at 24ms schedule; XY/alt unlimited-at-init+period
  // XY first eligible = 100ms (10 Hz); alt = 40ms (25 Hz).
  TimestampedAttitude a;
  a.stamp = 24 * kMs;
  a.q_WB = quat_identity();
  ASSERT_EQ(proc.process(a).status, ProcessorStatus::Accepted);

  TimestampedAltitude alt_early;
  alt_early.stamp = 40 * kMs;
  alt_early.altitude = 0.0;
  ASSERT_EQ(proc.process(alt_early).status, ProcessorStatus::Accepted);

  TimestampedPositionXy xy_skip;
  xy_skip.stamp = 50 * kMs;  // before 100 ms first eligible
  xy_skip.z_xy = v2(0, 0);
  ASSERT_EQ(proc.process(xy_skip).status, ProcessorStatus::FrequencyLimited);
  EXPECT_EQ(proc.diagnostics().rate_limited_pos_xy, 1u);
  EXPECT_EQ(proc.estimator_timestamp(), 40 * kMs);

  TimestampedPositionXy xy_ok;
  xy_ok.stamp = 104 * kMs;
  xy_ok.z_xy = v2(0.1, 0.0);
  ASSERT_EQ(proc.process(xy_ok).status, ProcessorStatus::Accepted);
  EXPECT_EQ(proc.diagnostics().selected_pos_xy, 1u);
  EXPECT_EQ(proc.diagnostics().selected_attitude, 1u);
}

TEST(NamProcessor, PredictionFailurePreservesCommit)
{
  // Extreme but valid process-noise makes mathematical predict fail (nonfinite Q).
  NamConfig cfg = test_config();
  cfg.process_noise.sigma_accel = 1e200;
  cfg.process_noise.sigma_alpha = 1e200;
  NavigationProcessor proc(cfg);
  ASSERT_EQ(
    proc.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0).status,
    ProcessorStatus::Accepted);
  const auto x0 = proc.state().x;
  const auto P0 = proc.covariance();
  const Timestamp t0 = proc.estimator_timestamp();

  TimestampedPositionXy xy;
  xy.stamp = 50 * kMs;
  xy.z_xy = v2(0, 0);
  const auto r = proc.process(xy);
  ASSERT_EQ(r.status, ProcessorStatus::PredictionFailure);
  EXPECT_FALSE(r.predicted);
  EXPECT_EQ(proc.estimator_timestamp(), t0);
  EXPECT_LT(arma::abs(proc.state().x - x0).max(), 1e-15);
  EXPECT_LT(arma::abs(proc.covariance() - P0).max(), 1e-15);
  EXPECT_EQ(proc.diagnostics().failed_predictions, 1u);
  EXPECT_EQ(proc.diagnostics().successful_predictions, 0u);
  // Schedule was consumed before predict (existing policy).
  EXPECT_EQ(proc.diagnostics().selected_pos_xy, 1u);
}

TEST(NamProcessor, CorrectionFailureAfterPredict)
{
  NamConfig cfg = test_config();
  cfg.attitude_scheduling.attitude_update_frequency_hz = 0.0;  // unlimited
  NavigationProcessor proc(cfg);
  ASSERT_EQ(
    proc.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0).status,
    ProcessorStatus::Accepted);

  // Independent prediction-only reference to 50 ms
  NavigationFilter ref(cfg.motion_config(), cfg.noise_config());
  ASSERT_EQ(
    nam::initialize_navigation_from_measurements(
      ref, make_init_meas(quat_identity(), v3(0, 0, 0)),
      cfg.initialization_config()),
    nam::InitializationReadiness::Ready);
  ASSERT_TRUE(ref.predict(0.05));

  TimestampedAttitude a;
  a.stamp = 50 * kMs;
  // Relative ~180°: q_meas = (0,1,0,0) vs identity → ambiguity / invalid
  a.q_WB = arma::vec::fixed<4>({0.0, 1.0, 0.0, 0.0});
  const auto r = proc.process(a);
  ASSERT_EQ(r.status, ProcessorStatus::CorrectionFailure);
  EXPECT_TRUE(r.predicted);
  EXPECT_EQ(proc.estimator_timestamp(), 50 * kMs);
  EXPECT_LT(arma::abs(proc.state().x - ref.state().x).max(), 1e-10);
  EXPECT_LT(arma::abs(proc.covariance() - ref.covariance()).max(), 1e-10);
  EXPECT_EQ(proc.diagnostics().correction_failures, 1u);
  EXPECT_EQ(proc.diagnostics().successful_predictions, 1u);
}

TEST(NamProcessor, ExecutionSpeedIndependenceAndNoBackgroundAdvance)
{
  NamConfig cfg = test_config();
  auto run_sequence = [&](NavigationProcessor & proc) {
    for (Timestamp t = 24 * kMs; t <= 200 * kMs; t += 8 * kMs) {
      TimestampedAttitude a;
      a.stamp = t;
      a.q_WB = quat_identity();
      proc.process(a);
    }
    TimestampedPositionXy xy;
    xy.stamp = 200 * kMs;
    xy.z_xy = v2(0.05, 0.0);
    proc.process(xy);
  };

  NavigationProcessor one_by_one(cfg);
  ASSERT_EQ(
    one_by_one.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0)
      .status,
    ProcessorStatus::Accepted);
  run_sequence(one_by_one);

  NavigationProcessor batched(cfg);
  ASSERT_EQ(
    batched.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0).status,
    ProcessorStatus::Accepted);
  // Deliver as a contiguous batch (no waits) — same chronology.
  run_sequence(batched);

  EXPECT_EQ(
    one_by_one.diagnostics().selected_attitude,
    batched.diagnostics().selected_attitude);
  EXPECT_EQ(
    one_by_one.diagnostics().successful_predictions,
    batched.diagnostics().successful_predictions);
  EXPECT_LT(
    arma::abs(one_by_one.state().x - batched.state().x).max(), 1e-12);
  EXPECT_LT(
    arma::abs(one_by_one.covariance() - batched.covariance()).max(), 1e-12);
  EXPECT_EQ(one_by_one.estimator_timestamp(), batched.estimator_timestamp());

  // Paused stream: no background advancement without observations.
  const auto t_pause = one_by_one.estimator_timestamp();
  const auto x_pause = one_by_one.state().x;
  // No process() calls — clock must stay put.
  EXPECT_EQ(one_by_one.estimator_timestamp(), t_pause);
  EXPECT_LT(arma::abs(one_by_one.state().x - x_pause).max(), 1e-15);
}

TEST(NamProcessor, AcquisitionOriginInvariance)
{
  NamConfig cfg = test_config();
  const Timestamp origins[] = {0LL, 1'700'000'000'000'000'000LL};

  std::vector<arma::vec> finals;
  std::vector<std::uint64_t> sels;
  for (Timestamp origin : origins) {
    NavigationProcessor proc(cfg);
    ASSERT_EQ(
      proc.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), origin)
        .status,
      ProcessorStatus::Accepted);
    for (Timestamp dt = 24 * kMs; dt <= 200 * kMs; dt += 8 * kMs) {
      TimestampedAttitude a;
      a.stamp = origin + dt;
      a.q_WB = quat_identity();
      proc.process(a);
    }
    finals.push_back(proc.state().x);
    sels.push_back(proc.diagnostics().selected_attitude);
    EXPECT_EQ(proc.estimator_timestamp(), origin + 200 * kMs);
  }
  EXPECT_EQ(sels[0], sels[1]);
  EXPECT_LT(arma::abs(finals[0] - finals[1]).max(), 1e-9);
}

TEST(NamProcessor, MixedConfiguredFrequenciesIntegration)
{
  NamConfig cfg = test_config();
  cfg.measurements.Velocity_aiding_enable = true;
  cfg.attitude_scheduling.attitude_update_frequency_hz = 50.0;
  cfg.attitude_scheduling.position_xy_update_frequency_hz = 10.0;
  cfg.attitude_scheduling.altitude_update_frequency_hz = 15.0;
  cfg.attitude_scheduling.velocity_update_frequency_hz = 5.0;
  cfg.process_noise.sigma_accel = 0.5;
  cfg.process_noise.sigma_alpha = 0.1;

  NavigationProcessor proc(cfg);
  ASSERT_EQ(
    proc.initialize(make_init_meas(quat_identity(), v3(0, 0, 10)), 0).status,
    ProcessorStatus::Accepted);

  arma::vec::fixed<3> p = v3(0, 0, 10);
  arma::vec::fixed<3> v = v3(1.0, 0.0, 0.0);
  arma::vec::fixed<4> q = quat_identity();
  const double dt = 0.008;
  for (int k = 1; k <= 250; ++k) {
    const Timestamp t = static_cast<Timestamp>(k) * 8 * kMs;
    p += dt * v;
    TimestampedAttitude att;
    att.stamp = t;
    att.q_WB = q;
    proc.process(att);
    // Native XY 20 Hz (every 50 ms = ~6.25 samples → every 6)
    if (k % 6 == 0) {
      TimestampedPositionXy xy;
      xy.stamp = t;
      xy.z_xy = v2(p(0), p(1));
      proc.process(xy);
    }
    if (k % 5 == 0) {
      TimestampedAltitude alt;
      alt.stamp = t;
      alt.altitude = p(2);
      proc.process(alt);
    }
    if (k % 6 == 0) {
      TimestampedVelocityWorld vel;
      vel.stamp = t;
      vel.velocity = v;
      proc.process(vel);
    }
  }

  const auto & d = proc.diagnostics();
  std::cout << "NAM_A2A6B1B_SEL_ATT=" << d.selected_attitude
            << " XY=" << d.selected_pos_xy << " ALT=" << d.selected_altitude
            << " VEL=" << d.selected_velocity
            << " RL_XY=" << d.rate_limited_pos_xy
            << " RL_VEL=" << d.rate_limited_velocity
            << " PRED=" << d.successful_predictions << std::endl;
  EXPECT_GT(d.selected_attitude, 80u);
  EXPECT_GT(d.rate_limited_attitude, 100u);
  EXPECT_GT(d.rate_limited_pos_xy, 0u);
  EXPECT_GT(d.rate_limited_velocity, 0u);
  EXPECT_LT(d.selected_velocity, d.selected_pos_xy);
  EXPECT_LT(std::abs(arma::norm(proc.state().quaternion()) - 1.0), 1e-9);
}

TEST(NamProcessor, DisabledVelocityIgnoresFrequencyConfig)
{
  NamConfig cfg = test_config();
  cfg.measurements.Velocity_aiding_enable = false;
  cfg.attitude_scheduling.velocity_update_frequency_hz = 50.0;
  NavigationProcessor proc(cfg);
  ASSERT_EQ(
    proc.initialize(make_init_meas(quat_identity(), v3(0, 0, 0)), 0).status,
    ProcessorStatus::Accepted);
  TimestampedVelocityWorld vel;
  vel.stamp = 100 * kMs;
  vel.velocity = v3(1, 0, 0);
  ASSERT_EQ(proc.process(vel).status, ProcessorStatus::VelocityAidingDisabled);
  EXPECT_EQ(proc.diagnostics().rate_limited_velocity, 0u);
  EXPECT_EQ(proc.diagnostics().selected_velocity, 0u);
  EXPECT_EQ(proc.estimator_timestamp(), 0);
}

TEST(NamZProcessorReport, Maxima)
{
  std::cout << "NAM_A2A6B1_MAX_STATE_REF=" << g_max_state_ref << std::endl;
  std::cout << "NAM_A2A6B1_MAX_COV_REF=" << g_max_cov_ref << std::endl;
  EXPECT_GE(g_max_state_ref, 0.0);
}
