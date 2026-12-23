/**
 * NAM-A3.6a.1: regular estimator cycle, selection, multi-sensor execution,
 * camera-prior causality, and scheduling invariants (Gates A–C).
 */

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <tuple>
#include <vector>

#include <gtest/gtest.h>

#include "camera_model.hpp"
#include "estimator_cycle.hpp"
#include "nam_config.hpp"
#include "navigation_lifecycle.hpp"
#include "quaternion_math.hpp"
#include "timestamp.hpp"
#include "timestamped_navigation_measurements.hpp"

using nam::ActivationRequestStatus;
using nam::CameraEvent;
using nam::CameraModelConfig;
using nam::CameraPriorStatus;
using nam::EstimatorCycleConfig;
using nam::EstimatorModality;
using nam::LifecyclePhase;
using nam::MeasurementIdentity;
using nam::NamConfig;
using nam::NavigationLifecycle;
using nam::ProcessorStatus;
using nam::Timestamp;
using nam::TimestampedAltitude;
using nam::TimestampedAttitude;
using nam::TimestampedNavigationMeasurement;
using nam::TimestampedPositionXy;
using nam::TimestampedPositionXyz;
using nam::estimator_cycle_period_ns;
using nam::make_default_slam_payload_camera_model;
using nam::quat_identity;

namespace
{

constexpr Timestamp kMs = 1000000LL;
constexpr Timestamp kPeriod50Hz = 20 * kMs;  // 20 ms

std::string artifacts_dir()
{
  std::string dir;
  if (const char * e = std::getenv("NAM_A36A1_ARTIFACTS_DIR")) {
    dir = e;
  } else {
    dir = "docs/nam-a3-6a-1/artifacts";
  }
  const std::string cmd = "mkdir -p \"" + dir + "\"";
  (void)std::system(cmd.c_str());
  return dir;
}

arma::mat::fixed<3, 3> eye3(double s = 1.0)
{
  arma::mat::fixed<3, 3> M;
  M.eye();
  M *= s;
  return M;
}

MeasurementIdentity id_of(std::uint64_t obs)
{
  return MeasurementIdentity{1, obs};
}

TimestampedAttitude make_att(Timestamp t, std::uint64_t obs)
{
  TimestampedAttitude a;
  a.stamp = t;
  a.q_WB = quat_identity();
  a.R_theta = eye3(0.01);
  a.identity = id_of(obs);
  return a;
}

TimestampedPositionXy make_xy(Timestamp t, std::uint64_t obs, double x = 1.0)
{
  TimestampedPositionXy m;
  m.stamp = t;
  m.z_xy = arma::vec::fixed<2>({x, 2.0});
  m.R_xy = arma::mat::fixed<2, 2>();
  m.R_xy->eye();
  (*m.R_xy) *= 0.25;
  m.identity = id_of(obs);
  return m;
}

TimestampedAltitude make_alt(Timestamp t, std::uint64_t obs, double z = 10.0)
{
  TimestampedAltitude m;
  m.stamp = t;
  m.altitude = z;
  m.altitude_variance = 0.05;
  m.identity = id_of(obs);
  return m;
}

TimestampedPositionXyz make_xyz(Timestamp t, std::uint64_t obs, double x = 0.0)
{
  TimestampedPositionXyz m;
  m.stamp = t;
  m.z_xyz = arma::vec::fixed<3>({x, 2.0, 5.0});
  m.R_xyz = eye3(0.25);
  m.identity = id_of(obs);
  return m;
}

NamConfig cycle_cfg(double cycle_hz = 50.0, double att_hz = 50.0)
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.lifecycle.Initialization_mode = 0;  // instantaneous
  c.lifecycle.Position_initialization_mode = 0;  // XYZ (simpler sync)
  c.lifecycle.Initialization_sync_tolerance_ms = 50.0;
  // Nonzero reorder window so synchronized init samples share an epoch.
  c.measurement_buffering.Measurement_reorder_window_ms = 50.0;
  c.estimator_cycle.Estimator_cycle_enable = true;
  c.estimator_cycle.Estimator_cycle_frequency_Hz = cycle_hz;
  c.attitude_scheduling.attitude_update_frequency_hz = att_hz;
  c.attitude_scheduling.position_xy_update_frequency_hz = 0.0;
  c.attitude_scheduling.position_xyz_update_frequency_hz = 0.0;
  c.attitude_scheduling.altitude_update_frequency_hz = 0.0;
  c.camera_time_prior.Camera_prior_enable = true;
  c.camera_time_prior.Camera_prior_mode = 0;
  c.historical_attitude.Initialization_attitude_history_min_samples = 2;
  c.historical_attitude.Initialization_attitude_history_min_span_s = 0.01;
  c.historical_position.Initialization_position_history_min_samples = 2;
  c.historical_position.Initialization_position_history_min_span_s = 0.01;
  EXPECT_TRUE(c.is_valid());
  return c;
}

void init_lifecycle(NavigationLifecycle & life, Timestamp t0)
{
  // Instantaneous Mode 0 needs a short pre-t0 sample plus a synchronized set.
  life.submit(make_att(t0 - 20 * kMs, 1));
  life.submit(make_xyz(t0 - 20 * kMs, 2, 0.0));
  life.submit(make_att(t0, 3));
  life.submit(make_xyz(t0, 4, 0.0));
  life.flush();
  ASSERT_EQ(
    life.request_activation().status, ActivationRequestStatus::InitializedNow);
  ASSERT_EQ(life.phase(), LifecyclePhase::Initialized);
  if (life.config().estimator_cycle.Estimator_cycle_enable) {
    ASSERT_TRUE(life.estimator_cycle().is_armed());
  }
}

}  // namespace

TEST(NamEstimatorCycleConfig, PeriodAndValidation)
{
  EXPECT_EQ(estimator_cycle_period_ns(50.0), kPeriod50Hz);
  EXPECT_EQ(estimator_cycle_period_ns(25.0), 40 * kMs);
  EXPECT_EQ(estimator_cycle_period_ns(0.0), 0);
  EXPECT_EQ(estimator_cycle_period_ns(-1.0), 0);

  NamConfig ok = NamConfig::ShippedDefaults();
  EXPECT_TRUE(ok.is_valid());
  EXPECT_TRUE(ok.estimator_cycle.Estimator_cycle_enable);
  EXPECT_DOUBLE_EQ(ok.estimator_cycle.Estimator_cycle_frequency_Hz, 50.0);

  NamConfig bad = ok;
  bad.estimator_cycle.Estimator_cycle_frequency_Hz = 25.0;  // < attitude 50
  EXPECT_FALSE(bad.is_valid());

  NamConfig alt = ok;
  alt.estimator_cycle.Estimator_cycle_frequency_Hz = 100.0;
  alt.attitude_scheduling.attitude_update_frequency_hz = 50.0;
  EXPECT_TRUE(alt.is_valid());
}

TEST(NamEstimatorCycleGateA, Nominal50HzTimingAndLatestEligible)
{
  auto cfg = cycle_cfg(50.0, 50.0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 1000 * kMs;
  init_lifecycle(life, t0);

  // Raw AHRS-like 8 ms samples in first cycle (t0, t0+20ms].
  std::uint64_t obs = 10;
  for (Timestamp t = t0 + 8 * kMs; t <= t0 + 16 * kMs; t += 8 * kMs) {
    life.submit(make_att(t, obs++));
  }
  // Not due yet: frontier must reach cycle end.
  life.advance_watermark(t0 + 16 * kMs);
  EXPECT_EQ(life.diagnostics().estimator_cycle.cycles_completed, 0u);

  life.advance_watermark(t0 + kPeriod50Hz);
  EXPECT_EQ(life.diagnostics().estimator_cycle.cycles_completed, 1u);
  // Matching cycle/attitude Hz → scheduler unlimited; latest of 8/16 selected.
  EXPECT_EQ(life.diagnostics().estimator_cycle.selected_attitude, 1u);
  EXPECT_GE(life.diagnostics().estimator_cycle.superseded, 1u);

  // Second cycle (20,40]: samples 24,32 → latest 32.
  life.submit(make_att(t0 + 24 * kMs, obs++));
  life.submit(make_att(t0 + 32 * kMs, obs++));
  life.advance_watermark(t0 + 2 * kPeriod50Hz);
  EXPECT_EQ(life.diagnostics().estimator_cycle.cycles_completed, 2u);
  EXPECT_EQ(life.diagnostics().estimator_cycle.selected_attitude, 2u);
  EXPECT_GE(life.diagnostics().estimator_cycle.superseded, 2u);
  EXPECT_EQ(life.processor().estimator_timestamp(), t0 + 2 * kPeriod50Hz);
}

TEST(NamEstimatorCycleGateA, MultipleModalitiesOneCycle)
{
  // XY+alt path so two position modalities can share one cycle.
  auto cfg = cycle_cfg(50.0, 0.0);
  cfg.lifecycle.Position_initialization_mode = 1;
  ASSERT_TRUE(cfg.is_valid());
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 2000 * kMs;
  life.submit(make_att(t0 - 20 * kMs, 1));
  life.submit(make_xy(t0 - 20 * kMs, 2, 0.0));
  life.submit(make_alt(t0 - 20 * kMs, 3, 5.0));
  life.submit(make_att(t0, 4));
  life.submit(make_xy(t0, 5, 0.0));
  life.submit(make_alt(t0, 6, 5.0));
  life.flush();
  ASSERT_EQ(
    life.request_activation().status, ActivationRequestStatus::InitializedNow);

  const Timestamp t = t0 + 15 * kMs;
  life.submit(make_att(t, 10));
  life.submit(make_xy(t, 11, 3.0));
  life.submit(make_alt(t, 12, 7.0));
  life.advance_watermark(t0 + kPeriod50Hz);

  EXPECT_EQ(life.diagnostics().estimator_cycle.cycles_completed, 1u);
  EXPECT_EQ(life.diagnostics().estimator_cycle.selected_attitude, 1u);
  EXPECT_EQ(
    life.diagnostics().estimator_cycle.selected_horizontal_position, 1u);
  EXPECT_EQ(life.diagnostics().estimator_cycle.selected_altitude, 1u);
  EXPECT_GE(
    life.diagnostics().estimator_cycle.acquisition_alignment_predictions, 1u);
  EXPECT_EQ(life.processor().estimator_timestamp(), t0 + kPeriod50Hz);
}

TEST(NamEstimatorCycleGateA, EmptyCycleStillTails)
{
  auto cfg = cycle_cfg();
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 3000 * kMs;
  init_lifecycle(life, t0);
  const auto preds0 = life.processor().diagnostics().successful_predictions;
  life.advance_watermark(t0 + kPeriod50Hz);
  EXPECT_EQ(life.diagnostics().estimator_cycle.cycles_completed, 1u);
  EXPECT_EQ(life.diagnostics().estimator_cycle.empty_cycles, 1u);
  EXPECT_EQ(life.diagnostics().estimator_cycle.tail_predictions, 1u);
  EXPECT_EQ(
    life.processor().diagnostics().successful_predictions, preds0 + 1);
  EXPECT_EQ(life.processor().estimator_timestamp(), t0 + kPeriod50Hz);
}

TEST(NamEstimatorCycleGateA, FutureObservationsRetained)
{
  auto cfg = cycle_cfg(50.0, 0.0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 4000 * kMs;
  init_lifecycle(life, t0);
  life.submit(make_xyz(t0 + 10 * kMs, 10));
  life.submit(make_xyz(t0 + 35 * kMs, 11));  // future for first cycle
  life.advance_watermark(t0 + kPeriod50Hz);
  EXPECT_EQ(life.diagnostics().estimator_cycle.selected_position_xyz, 1u);
  life.advance_watermark(t0 + 2 * kPeriod50Hz);
  EXPECT_EQ(life.diagnostics().estimator_cycle.selected_position_xyz, 2u);
}

TEST(NamEstimatorCycleGateA, AlternativeCycleFrequency)
{
  auto cfg = cycle_cfg(25.0, 25.0);
  ASSERT_TRUE(cfg.is_valid());
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 5000 * kMs;
  init_lifecycle(life, t0);
  const Timestamp T = estimator_cycle_period_ns(25.0);
  life.advance_watermark(t0 + T);
  EXPECT_EQ(life.diagnostics().estimator_cycle.cycles_completed, 1u);
  EXPECT_EQ(life.processor().estimator_timestamp(), t0 + T);
}

TEST(NamEstimatorCycleGateA, LongRunNoTimingDrift)
{
  auto cfg = cycle_cfg(50.0, 0.0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 6000 * kMs;
  init_lifecycle(life, t0);
  const int N = 200;
  for (int i = 1; i <= N; ++i) {
    life.advance_watermark(t0 + static_cast<Timestamp>(i) * kPeriod50Hz);
  }
  EXPECT_EQ(life.diagnostics().estimator_cycle.cycles_completed,
    static_cast<std::uint64_t>(N));
  EXPECT_EQ(
    life.processor().estimator_timestamp(),
    t0 + static_cast<Timestamp>(N) * kPeriod50Hz);
  EXPECT_EQ(
    life.diagnostics().estimator_cycle.current_cycle_end,
    t0 + static_cast<Timestamp>(N + 1) * kPeriod50Hz);
}

TEST(NamEstimatorCycleGateB, DistinctTimestampsChronologicalPredict)
{
  auto cfg = cycle_cfg(50.0, 0.0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 7000 * kMs;
  init_lifecycle(life, t0);
  life.submit(make_xyz(t0 + 5 * kMs, 10));
  life.submit(make_att(t0 + 12 * kMs, 11));
  const auto preds0 = life.processor().diagnostics().successful_predictions;
  life.advance_watermark(t0 + kPeriod50Hz);
  // 2 acquisition alignments + 1 tail (12→20).
  EXPECT_EQ(
    life.diagnostics().estimator_cycle.acquisition_alignment_predictions, 2u);
  EXPECT_EQ(life.diagnostics().estimator_cycle.tail_predictions, 1u);
  EXPECT_EQ(
    life.processor().diagnostics().successful_predictions, preds0 + 3);
  EXPECT_EQ(life.diagnostics().estimator_cycle.zero_duration_skips, 0u);
}

TEST(NamEstimatorCycleGateB, RepeatedModalityPreventedAndAcrossCycles)
{
  // Direct orchestrator selection: ≤1 latest per modality per window.
  nam::EstimatorCycleOrchestrator orch;
  ASSERT_TRUE(orch.configure(50.0, 50));
  const Timestamp t0 = 8000 * kMs;
  orch.arm(t0);
  orch.admit_navigation(make_xyz(t0 + 5 * kMs, 10, 1.0));
  orch.admit_navigation(make_xyz(t0 + 10 * kMs, 11, 2.0));
  auto plan = orch.finalize_select(
    t0 + kPeriod50Hz,
    [](const void *, EstimatorModality, Timestamp) { return true; },
    nullptr,
    [](const void *, nam::NavigationMeasurementType) { return true; },
    nullptr,
    [](const void *, const TimestampedNavigationMeasurement &) {
      return true;
    },
    nullptr);
  ASSERT_TRUE(plan.has_value());
  ASSERT_EQ(plan->events.size(), 1u);
  EXPECT_EQ(plan->events[0].stamp, t0 + 10 * kMs);
  EXPECT_EQ(plan->superseded_count, 1u);

  orch.admit_navigation(make_xyz(t0 + 30 * kMs, 12, 3.0));
  auto plan2 = orch.finalize_select(
    t0 + 2 * kPeriod50Hz,
    [](const void *, EstimatorModality, Timestamp) { return true; },
    nullptr,
    [](const void *, nam::NavigationMeasurementType) { return true; },
    nullptr,
    [](const void *, const TimestampedNavigationMeasurement &) {
      return true;
    },
    nullptr);
  ASSERT_TRUE(plan2.has_value());
  ASSERT_EQ(plan2->events.size(), 1u);
  EXPECT_EQ(plan2->events[0].stamp, t0 + 30 * kMs);
  EXPECT_EQ(orch.diagnostics().selected_position_xyz, 2u);
  EXPECT_EQ(orch.diagnostics().repeated_modality_violations, 0u);

  // Lifecycle path: successive cycles accept the modality again after predict.
  auto cfg = cycle_cfg(50.0, 0.0);
  NavigationLifecycle life(cfg);
  init_lifecycle(life, t0);
  life.submit(make_xyz(t0 + 10 * kMs, 20, 1.0));
  life.submit(make_xyz(t0 + 50 * kMs, 21, 2.0));  // future for first cycle
  life.advance_watermark(t0 + 3 * kPeriod50Hz + 50 * kMs);
  EXPECT_EQ(life.diagnostics().estimator_cycle.selected_position_xyz, 2u);
  EXPECT_EQ(life.diagnostics().estimator_cycle.repeated_modality_violations, 0u);
  EXPECT_GE(
    life.diagnostics().estimator_cycle.tail_predictions +
      life.diagnostics().estimator_cycle.acquisition_alignment_predictions,
    2u);
}

TEST(NamEstimatorCycleGateB, MockVisualFrameNoIntermediatePredict)
{
  auto cfg = cycle_cfg(50.0, 0.0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 9000 * kMs;
  init_lifecycle(life, t0);
  const auto preds0 = life.processor().diagnostics().successful_predictions;
  life.admit_visual_frame_mock_for_test(t0 + 10 * kMs, 25);
  life.advance_watermark(t0 + kPeriod50Hz);
  EXPECT_EQ(life.diagnostics().estimator_cycle.selected_visual_frame, 1u);
  // Only tail predict (mock does not call process).
  EXPECT_EQ(
    life.diagnostics().estimator_cycle.acquisition_alignment_predictions, 0u);
  EXPECT_EQ(life.diagnostics().estimator_cycle.tail_predictions, 1u);
  EXPECT_EQ(
    life.processor().diagnostics().successful_predictions, preds0 + 1);
}

TEST(NamEstimatorCycleGateB, NoRedundantTailWhenEventAtHorizon)
{
  auto cfg = cycle_cfg(50.0, 0.0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 10000 * kMs;
  init_lifecycle(life, t0);
  life.submit(make_xyz(t0 + kPeriod50Hz, 10));
  life.advance_watermark(t0 + kPeriod50Hz);
  EXPECT_EQ(
    life.diagnostics().estimator_cycle.acquisition_alignment_predictions, 1u);
  EXPECT_EQ(life.diagnostics().estimator_cycle.tail_predictions, 0u);
  EXPECT_EQ(life.processor().estimator_timestamp(), t0 + kPeriod50Hz);
}

TEST(NamEstimatorCycleGateC, CameraPriorCausalInterleave)
{
  auto cfg = cycle_cfg(50.0, 0.0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 11000 * kMs;
  init_lifecycle(life, t0);

  CameraModelConfig model = make_default_slam_payload_camera_model();
  model.generation = 1;

  // Window (0,20]: XYZ@5, cam@12, att@16 → prior must include XYZ, exclude att.
  life.submit(make_xyz(t0 + 5 * kMs, 10, 4.0));
  life.submit(make_att(t0 + 16 * kMs, 11));
  CameraEvent ce;
  ce.acquisition_stamp = t0 + 12 * kMs;
  ce.sequence = 1;
  ce.calibration_generation = 1;
  ce.event_id = 1;
  life.admit_camera_event(ce, model);
  life.flush();
  life.advance_watermark(t0 + kPeriod50Hz);

  ASSERT_TRUE(life.last_camera_prior().has_value());
  EXPECT_EQ(life.last_camera_prior()->status, CameraPriorStatus::Ok);
  EXPECT_EQ(life.last_camera_prior()->prior_epoch, t0 + 12 * kMs);
  EXPECT_TRUE(life.last_camera_prior()->temporary_prediction);
  // Causal: XYZ@5 applied before prior; attitude@16 must not affect t_c=12.
  EXPECT_GT(life.last_camera_prior()->nav.position_world()(0), 2.0);
  EXPECT_EQ(life.processor().estimator_timestamp(), t0 + kPeriod50Hz);
  EXPECT_GT(life.processor().estimator_timestamp(), t0 + 12 * kMs);
}

TEST(NamEstimatorCycleGateC, MultipleCameraPriorsOneCycle)
{
  auto cfg = cycle_cfg(50.0, 0.0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 12000 * kMs;
  init_lifecycle(life, t0);
  CameraModelConfig model = make_default_slam_payload_camera_model();
  model.generation = 1;
  for (int i = 0; i < 3; ++i) {
    CameraEvent ce;
    ce.acquisition_stamp = t0 + (4 + 5 * i) * kMs;
    ce.sequence = static_cast<std::uint64_t>(i + 1);
    ce.calibration_generation = 1;
    ce.event_id = static_cast<std::uint64_t>(i + 1);
    life.admit_camera_event(ce, model);
  }
  life.advance_watermark(t0 + kPeriod50Hz);
  EXPECT_EQ(life.diagnostics().estimator_cycle.camera_events_in_cycles, 3u);
  EXPECT_EQ(life.diagnostics().camera_prior.priors_ok, 3u);
  EXPECT_EQ(life.processor().estimator_timestamp(), t0 + kPeriod50Hz);
}

TEST(NamEstimatorCycleGateC, CameraPriorNonmutationMatched)
{
  auto run = [](bool cam_enable) {
    auto cfg = cycle_cfg(50.0, 0.0);
    cfg.camera_time_prior.Camera_prior_enable = cam_enable;
    NavigationLifecycle life(cfg);
    const Timestamp t0 = 13000 * kMs;
    init_lifecycle(life, t0);
    life.submit(make_xyz(t0 + 5 * kMs, 10, 1.5));
    life.submit(make_att(t0 + 12 * kMs, 11));
    if (cam_enable) {
      CameraModelConfig model = make_default_slam_payload_camera_model();
      model.generation = 1;
      CameraEvent ce;
      ce.acquisition_stamp = t0 + 10 * kMs;
      ce.sequence = 1;
      ce.calibration_generation = 1;
      ce.event_id = 1;
      life.admit_camera_event(ce, model);
    }
    life.advance_watermark(t0 + kPeriod50Hz);
    return life;
  };

  auto a = run(false);
  auto b = run(true);
  EXPECT_EQ(
    a.diagnostics().estimator_cycle.cycles_completed,
    b.diagnostics().estimator_cycle.cycles_completed);
  EXPECT_EQ(
    a.diagnostics().estimator_cycle.selected_attitude,
    b.diagnostics().estimator_cycle.selected_attitude);
  EXPECT_EQ(
    a.diagnostics().estimator_cycle.selected_position_xyz,
    b.diagnostics().estimator_cycle.selected_position_xyz);
  EXPECT_EQ(
    a.diagnostics().estimator_cycle.acquisition_alignment_predictions,
    b.diagnostics().estimator_cycle.acquisition_alignment_predictions);
  EXPECT_EQ(
    a.diagnostics().estimator_cycle.tail_predictions,
    b.diagnostics().estimator_cycle.tail_predictions);
  EXPECT_EQ(a.processor().estimator_timestamp(),
    b.processor().estimator_timestamp());
  EXPECT_LT(
    arma::norm(a.state().position_world() - b.state().position_world()), 1e-12);
  EXPECT_LT(arma::norm(a.covariance() - b.covariance()), 1e-9);
}

TEST(NamEstimatorCycleGateD, MatchedS0S1NavigationAndPartition)
{
  auto run = [](bool cycle_enable) {
    auto cfg = cycle_cfg(50.0, 50.0);
    cfg.estimator_cycle.Estimator_cycle_enable = cycle_enable;
    // Keep processor attitude scheduling at 50 Hz for S0; S1 lifecycle
    // demotes matching rates to unlimited internally.
    NavigationLifecycle life(cfg);
    const Timestamp t0 = 20000 * kMs;
    init_lifecycle(life, t0);
    std::uint64_t obs = 100;
    double sum_xy_err2 = 0.0;
    int n_eval = 0;
    for (Timestamp t = t0 + 8 * kMs; t <= t0 + 1000 * kMs; t += 8 * kMs) {
      life.submit(make_att(t, obs++));
      if (((t - t0) % (32 * kMs)) == 0) {
        const double x_true = 0.5 * static_cast<double>(t - t0) * 1e-9;
        life.submit(make_xyz(t, obs++, x_true));
      }
    }
    life.flush();
    life.advance_watermark(t0 + 1000 * kMs);
    const double x = life.state().position_world()(0);
    const double x_true = 0.5 * 1.0;  // at t0+1000ms with x=0.5*(t-t0)*1e-9
    sum_xy_err2 = (x - x_true) * (x - x_true);
    n_eval = 1;
    return std::make_tuple(
      life.diagnostics().estimator_cycle,
      life.processor().diagnostics(),
      std::sqrt(sum_xy_err2 / static_cast<double>(n_eval)),
      life.state().position_world()(0),
      life.processor().estimator_timestamp());
  };

  auto [c0, p0, e0, x0, t0s] = run(false);
  auto [c1, p1, e1, x1, t1s] = run(true);

  std::ofstream f(artifacts_dir() + "/matched_s0_s1_lifecycle.csv");
  f << "strategy,cycles,selected_att,selected_xyz,proc_predictions,"
       "acq_pred,tail_pred,sum_dt,sum_dt2,final_x,xy_err,estimator_ns\n";
  f << "S0," << c0.cycles_completed << ',' << p0.selected_attitude << ','
    << p0.selected_pos_xyz << ',' << p0.successful_predictions << ",,,"
    << p0.sum_predict_dt_s << ",," << x0 << ',' << e0 << ',' << t0s << '\n';
  f << "S1," << c1.cycles_completed << ',' << c1.selected_attitude << ','
    << c1.selected_position_xyz << ',' << p1.successful_predictions << ','
    << c1.acquisition_alignment_predictions << ',' << c1.tail_predictions
    << ',' << c1.sum_predict_dt_s << ',' << c1.sum_predict_dt2_s2 << ',' << x1
    << ',' << e1 << ',' << t1s << '\n';
  f.close();

  EXPECT_EQ(c0.cycles_completed, 0u);
  EXPECT_EQ(c1.cycles_completed, 50u);
  EXPECT_GT(p0.successful_predictions, 0u);
  EXPECT_GT(p1.successful_predictions, 0u);
  // Existing noise parameters remain suitable (Case E1): both track x_true.
  EXPECT_LT(e0, 0.5);
  EXPECT_LT(e1, 0.5);
  std::cout << "NAM_A36A1_S0_PRED=" << p0.successful_predictions
            << " S1_CYCLES=" << c1.cycles_completed
            << " S1_PRED=" << p1.successful_predictions
            << " S0_ERR=" << e0 << " S1_ERR=" << e1 << std::endl;
}

TEST(NamEstimatorCycleGateA, WriteSchedulingTelemetry)
{
  auto cfg = cycle_cfg(50.0, 50.0);
  NavigationLifecycle life(cfg);
  const Timestamp t0 = 14000 * kMs;
  init_lifecycle(life, t0);
  std::uint64_t obs = 20;
  // 1 s of raw 125 Hz AHRS interleaved with 31.25 Hz XYZ (avoid late rejects).
  for (Timestamp t = t0 + 8 * kMs; t <= t0 + 1000 * kMs; t += 8 * kMs) {
    life.submit(make_att(t, obs++));
    if (((t - t0) % (32 * kMs)) == 0) {
      life.submit(make_xyz(t, obs++, static_cast<double>(t - t0) * 1e-9));
    }
  }
  life.advance_watermark(t0 + 1000 * kMs);
  const auto & cd = life.diagnostics().estimator_cycle;
  const auto & pd = life.processor().diagnostics();

  std::ofstream f(artifacts_dir() + "/gate_a_scheduling_telemetry.csv");
  f << "cycles,selected_att,selected_xyz,superseded,"
       "freq_discarded,acq_pred,tail_pred,proc_pred,sum_dt,sum_dt2\n";
  f << cd.cycles_completed << ',' << cd.selected_attitude << ','
    << cd.selected_position_xyz << ',' << cd.superseded << ','
    << cd.frequency_ineligible_discarded << ','
    << cd.acquisition_alignment_predictions << ',' << cd.tail_predictions
    << ',' << pd.successful_predictions << ',' << cd.sum_predict_dt_s << ','
    << cd.sum_predict_dt2_s2 << '\n';
  f.close();

  EXPECT_EQ(cd.cycles_completed, 50u);
  // Attitude correction rate tracks the 50 Hz cycle — far below raw 125 Hz.
  // Matching cycle/attitude frequencies avoid double decimation (≤1/cycle).
  EXPECT_LE(cd.selected_attitude, 50u);
  EXPECT_GE(cd.selected_attitude, 45u);
  EXPECT_GT(cd.superseded + cd.frequency_ineligible_discarded, 50u);
  EXPECT_EQ(cd.repeated_modality_violations, 0u);
  std::cout << "NAM_A36A1_CYCLES=" << cd.cycles_completed
            << " ATT_SEL=" << cd.selected_attitude
            << " XYZ_SEL=" << cd.selected_position_xyz
            << " ACQ=" << cd.acquisition_alignment_predictions
            << " TAIL=" << cd.tail_predictions << std::endl;
}
