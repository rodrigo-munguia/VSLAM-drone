/**
 * NAM-A3.4a: camera-time prior, temporary vs committed prediction, causality.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

// std::system used by artifacts_dir()

#include <gtest/gtest.h>

#include "camera_model.hpp"
#include "camera_time_prior.hpp"
#include "covariance_math.hpp"
#include "nam_config.hpp"
#include "navigation_filter.hpp"
#include "navigation_lifecycle.hpp"
#include "navigation_processor.hpp"
#include "quaternion_math.hpp"
#include "timestamp.hpp"
#include "timestamped_navigation_measurements.hpp"

using nam::CameraEvent;
using nam::CameraModelConfig;
using nam::CameraPriorMode;
using nam::CameraPriorStatus;
using nam::LandmarkAugmentStatus;
using nam::LandmarkId;
using nam::NamConfig;
using nam::NavigationFilter;
using nam::NavigationInitializationMeasurements;
using nam::NavigationLifecycle;
using nam::NavigationProcessor;
using nam::NavigationState;
using nam::ProcessorStatus;
using nam::Timestamp;
using nam::TimestampedAttitude;
using nam::TimestampedNavigationMeasurement;
using nam::TimestampedPositionXy;
using nam::kNavStateDim;
using nam::make_default_slam_payload_camera_model;
using nam::quat_identity;
using nam::timestamp_delta_seconds;

namespace
{

constexpr Timestamp kMs = 1000000LL;
constexpr Timestamp kSec = 1000000000LL;

std::string artifacts_dir()
{
  std::string dir;
  if (const char * e = std::getenv("NAM_A34A_ARTIFACTS_DIR")) {
    dir = e;
  } else {
    dir = "docs/nam-a3-4a/artifacts";
  }
  // Best-effort create so ctest cwd under build/ still works.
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

arma::vec::fixed<3> v3(double a, double b, double c)
{
  return arma::vec::fixed<3>({a, b, c});
}

NamConfig test_cfg()
{
  NamConfig c = NamConfig::ShippedDefaults();
  c.camera_time_prior.Camera_prior_enable = true;
  c.camera_time_prior.Camera_prior_mode = 0;
  c.attitude_scheduling.attitude_update_frequency_hz = 0.0;  // unlimited
  // A3.4a chronology tests use legacy per-measurement dispatch; cycle
  // causality is covered by NAM-A3.6a.1 Gate C tests.
  c.estimator_cycle.Estimator_cycle_enable = false;
  return c;
}

NavigationInitializationMeasurements init_meas()
{
  NavigationInitializationMeasurements m;
  m.set_attitude(quat_identity(), eye3(0.01));
  m.set_position_xyz(v3(1.0, 2.0, 3.0), eye3(0.25));
  return m;
}

CameraModelConfig cam()
{
  return make_default_slam_payload_camera_model();
}

double max_abs_diff(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

}  // namespace

TEST(CameraTimePrior, TemporaryDoesNotMutateFilterClockOrCounters)
{
  NamConfig cfg = test_cfg();
  NavigationProcessor proc(cfg);
  ASSERT_EQ(proc.initialize(init_meas(), 10 * kMs).status, ProcessorStatus::Accepted);

  const auto x0 = proc.filter().augmented_state();
  const auto P0 = proc.filter().augmented_covariance();
  const auto t0 = proc.estimator_timestamp();
  const auto pred0 = proc.diagnostics().successful_predictions;
  const auto att0 = proc.diagnostics().accepted_attitude;

  CameraModelConfig model = cam();
  model.generation = 1;
  auto r = proc.request_camera_prior(10 * kMs + 20 * kMs, model, CameraPriorMode::Temporary);
  ASSERT_EQ(r.status, CameraPriorStatus::Ok);
  EXPECT_TRUE(r.temporary_prediction);
  EXPECT_FALSE(r.committed_prediction);
  EXPECT_EQ(proc.estimator_timestamp(), t0);
  EXPECT_EQ(proc.diagnostics().successful_predictions, pred0);
  EXPECT_EQ(proc.diagnostics().accepted_attitude, att0);
  EXPECT_EQ(arma::abs(proc.filter().augmented_state() - x0).max(), 0.0);
  EXPECT_EQ(max_abs_diff(proc.filter().augmented_covariance(), P0), 0.0);
  // Zero-velocity init → position mean unchanged; covariance must grow.
  EXPECT_GT(max_abs_diff(r.P_RR, P0.submat(0, 0, kNavStateDim - 1, kNavStateDim - 1)), 0.0);
  EXPECT_NEAR(r.predict_dt_seconds, 0.02, 1e-12);
}

TEST(CameraTimePrior, CommittedAdvancesEstimatorClock)
{
  NamConfig cfg = test_cfg();
  NavigationProcessor proc(cfg);
  ASSERT_EQ(proc.initialize(init_meas(), 10 * kMs).status, ProcessorStatus::Accepted);
  const auto pred0 = proc.diagnostics().successful_predictions;

  CameraModelConfig model = cam();
  model.generation = 1;
  auto r = proc.request_camera_prior(10 * kMs + 40 * kMs, model, CameraPriorMode::Committed);
  ASSERT_EQ(r.status, CameraPriorStatus::Ok);
  EXPECT_TRUE(r.committed_prediction);
  EXPECT_EQ(proc.estimator_timestamp(), 10 * kMs + 40 * kMs);
  EXPECT_EQ(proc.diagnostics().successful_predictions, pred0 + 1);
}

TEST(CameraTimePrior, SamePriorMathematicalEquivalence)
{
  NamConfig cfg = test_cfg();
  NavigationProcessor a(cfg);
  NavigationProcessor b(cfg);
  ASSERT_EQ(a.initialize(init_meas(), 5 * kMs).status, ProcessorStatus::Accepted);
  ASSERT_EQ(b.initialize(init_meas(), 5 * kMs).status, ProcessorStatus::Accepted);

  CameraModelConfig model = cam();
  model.generation = 1;
  const Timestamp tc = 5 * kMs + 33 * kMs;
  auto rt = a.request_camera_prior(tc, model, CameraPriorMode::Temporary);
  auto rc = b.request_camera_prior(tc, model, CameraPriorMode::Committed);
  ASSERT_EQ(rt.status, CameraPriorStatus::Ok);
  ASSERT_EQ(rc.status, CameraPriorStatus::Ok);
  EXPECT_LT(arma::norm(rt.nav.x - rc.nav.x), 1e-12);
  EXPECT_LT(max_abs_diff(rt.P_RR, rc.P_RR), 1e-12);
  EXPECT_LT(arma::norm(rt.camera_pose.p_WC - rc.camera_pose.p_WC), 1e-12);
}

TEST(CameraTimePrior, LateCameraRejected)
{
  NamConfig cfg = test_cfg();
  NavigationProcessor proc(cfg);
  ASSERT_EQ(proc.initialize(init_meas(), 100 * kMs).status, ProcessorStatus::Accepted);
  TimestampedAttitude att;
  att.stamp = 150 * kMs;
  att.q_WB = quat_identity();
  att.R_theta = eye3(0.01);
  ASSERT_EQ(proc.process(att).status, ProcessorStatus::Accepted);
  ASSERT_EQ(proc.estimator_timestamp(), 150 * kMs);

  CameraModelConfig model = cam();
  model.generation = 1;
  auto r = proc.request_camera_prior(120 * kMs, model, CameraPriorMode::Temporary);
  EXPECT_EQ(r.status, CameraPriorStatus::LateCameraEvent);
}

TEST(CameraTimePrior, BeforeInitAndAtT0)
{
  NamConfig cfg = test_cfg();
  NavigationProcessor proc(cfg);
  CameraModelConfig model = cam();
  model.generation = 1;
  EXPECT_EQ(
    proc.request_camera_prior(1 * kMs, model, CameraPriorMode::Temporary).status,
    CameraPriorStatus::NotInitialized);

  ASSERT_EQ(proc.initialize(init_meas(), 50 * kMs).status, ProcessorStatus::Accepted);
  auto r0 = proc.request_camera_prior(50 * kMs, model, CameraPriorMode::Temporary);
  ASSERT_EQ(r0.status, CameraPriorStatus::Ok);
  EXPECT_FALSE(r0.temporary_prediction);
  EXPECT_EQ(r0.prior_epoch, 50 * kMs);
}

TEST(CameraTimePrior, FutureInformationNegativeControl)
{
  NamConfig cfg = test_cfg();
  NavigationProcessor proc(cfg);
  ASSERT_EQ(proc.initialize(init_meas(), 10 * kMs).status, ProcessorStatus::Accepted);

  CameraModelConfig model = cam();
  model.generation = 1;
  const Timestamp tc = 20 * kMs;
  auto prior = proc.request_camera_prior(tc, model, CameraPriorMode::Temporary);
  ASSERT_EQ(prior.status, CameraPriorStatus::Ok);
  const arma::vec::fixed<3> p_prior = prior.nav.position_world();

  // Substantial XY correction after tc.
  TimestampedPositionXy xy;
  xy.stamp = 40 * kMs;
  xy.z_xy = arma::vec::fixed<2>({100.0, -50.0});
  xy.R_xy = arma::eye(2, 2) * 0.01;
  ASSERT_EQ(proc.process(xy).status, ProcessorStatus::Accepted);

  // Re-request at tc must be late (estimator past tc) — not silently reuse posterior.
  auto late = proc.request_camera_prior(tc, model, CameraPriorMode::Temporary);
  EXPECT_EQ(late.status, CameraPriorStatus::LateCameraEvent);

  // Fresh processor: prior at tc before future correction differs from posterior.
  NavigationProcessor proc2(cfg);
  ASSERT_EQ(proc2.initialize(init_meas(), 10 * kMs).status, ProcessorStatus::Accepted);
  auto prior2 = proc2.request_camera_prior(tc, model, CameraPriorMode::Temporary);
  ASSERT_EQ(prior2.status, CameraPriorStatus::Ok);
  EXPECT_LT(arma::norm(prior2.nav.position_world() - p_prior), 1e-12);
  ASSERT_EQ(proc2.process(xy).status, ProcessorStatus::Accepted);
  EXPECT_GT(arma::norm(proc2.state().position_world() - p_prior), 1.0);
}

TEST(CameraTimePrior, EqualTimestampNavBeforeCamera)
{
  NamConfig cfg = test_cfg();
  cfg.measurement_buffering.Measurement_reorder_window_ms = 0.0;
  NavigationLifecycle life(cfg);
  // Instant init path for tight control.
  cfg.lifecycle.Initialization_mode = 0;
  NamConfig cfg2 = cfg;
  cfg2.lifecycle.Initialization_mode = 0;
  NavigationLifecycle life2(cfg2);

  // Use processor-level equal-stamp: predict once then correct then prior.
  NavigationProcessor proc(test_cfg());
  ASSERT_EQ(proc.initialize(init_meas(), 10 * kMs).status, ProcessorStatus::Accepted);

  TimestampedAttitude att;
  att.stamp = 30 * kMs;
  att.q_WB = quat_identity();
  att.R_theta = eye3(1e-4);
  ASSERT_EQ(proc.process(att).status, ProcessorStatus::Accepted);
  ASSERT_EQ(proc.estimator_timestamp(), 30 * kMs);

  CameraModelConfig model = cam();
  model.generation = 1;
  auto r = proc.request_camera_prior(30 * kMs, model, CameraPriorMode::Temporary);
  ASSERT_EQ(r.status, CameraPriorStatus::Ok);
  EXPECT_FALSE(r.temporary_prediction);
  EXPECT_EQ(r.prior_epoch, 30 * kMs);
  // Same-epoch second prior: no extra positive-duration prediction.
  auto r2 = proc.request_camera_prior(30 * kMs, model, CameraPriorMode::Committed);
  ASSERT_EQ(r2.status, CameraPriorStatus::Ok);
  EXPECT_FALSE(r2.committed_prediction);
}

TEST(CameraTimePrior, AugmentedLandmarksTemporaryNonmutation)
{
  for (std::size_t N : {std::size_t{0}, std::size_t{1}, std::size_t{25}, std::size_t{100}}) {
    NamConfig cfg = test_cfg();
    cfg.augmented_landmarks.Max_landmarks = 128;
    NavigationProcessor proc(cfg);
    ASSERT_EQ(proc.initialize(init_meas(), 1 * kMs).status, ProcessorStatus::Accepted)
      << "N=" << N;

    // Access filter via const_cast for augment through non-const API.
    // Production augment goes through filter owned by processor — use a sibling filter path:
    NavigationFilter filt(
      cfg.motion_config(), cfg.noise_config(), cfg.max_landmarks(),
      cfg.visual_correction_config());
    NavigationState nav = proc.state();
    arma::mat P = proc.covariance();
    ASSERT_TRUE(filt.initialize(nav, P));
    for (std::size_t i = 0; i < N; ++i) {
      const LandmarkId id = static_cast<LandmarkId>(1000 + i);
      arma::mat C = arma::zeros(filt.augmented_state().n_elem, 3);
      ASSERT_EQ(
        filt.augment_landmark(id, v3(double(i), 1.0, 2.0), C, eye3(0.05)).status,
        LandmarkAugmentStatus::Accepted)
        << "N=" << N << " i=" << i;
    }
    const auto x0 = filt.augmented_state();
    const auto P0 = filt.augmented_covariance();
    arma::vec xt;
    arma::mat Pt;
    ASSERT_TRUE(filt.predict_temporary(0.05, xt, Pt));
    EXPECT_EQ(arma::abs(filt.augmented_state() - x0).max(), 0.0);
    EXPECT_EQ(max_abs_diff(filt.augmented_covariance(), P0), 0.0);
    // Static landmark means unchanged in predicted state.
    for (std::size_t i = 0; i < N; ++i) {
      const arma::uword idx = static_cast<arma::uword>(kNavStateDim + 3 * i);
      EXPECT_NEAR(xt(idx), x0(idx), 1e-15);
      EXPECT_NEAR(xt(idx + 1), x0(idx + 1), 1e-15);
      EXPECT_NEAR(xt(idx + 2), x0(idx + 2), 1e-15);
    }
  }
}

TEST(CameraTimePrior, LifecycleChronologicalVsAsyncEquivalent)
{
  auto make_life = []() {
    NamConfig cfg = test_cfg();
    cfg.lifecycle.Initialization_mode = 0;
    cfg.lifecycle.Position_initialization_mode = 0;
    cfg.lifecycle.Initialization_sync_tolerance_ms = 50.0;
    cfg.measurement_buffering.Measurement_reorder_window_ms = 50.0;
    return NavigationLifecycle(cfg);
  };

  auto push_att = [](NavigationLifecycle & life, Timestamp t, std::uint64_t id) {
    TimestampedAttitude a;
    a.stamp = t;
    a.q_WB = quat_identity();
    a.R_theta = eye3(0.01);
    a.identity = {1, id};
    life.submit(a);
  };
  auto push_xyz = [](NavigationLifecycle & life, Timestamp t, std::uint64_t id) {
    nam::TimestampedPositionXyz p;
    p.stamp = t;
    p.z_xyz = v3(1.0, 2.0, 3.0);
    p.R_xyz = eye3(0.25);
    p.identity = {2, id};
    life.submit(p);
  };

  auto init_at = [&](NavigationLifecycle & life, Timestamp t0) {
    push_att(life, t0 - 20 * kMs, 1);
    push_xyz(life, t0 - 20 * kMs, 1);
    push_att(life, t0, 2);
    push_xyz(life, t0, 2);
    life.flush();
    EXPECT_EQ(
      life.request_activation().status,
      nam::ActivationRequestStatus::InitializedNow);
  };

  CameraModelConfig model = cam();
  model.generation = 1;
  const Timestamp t0 = 3000 * kMs;
  const Timestamp tc = t0 + 100 * kMs;

  // Chronological: nav at tc, then camera.
  NavigationLifecycle chron = make_life();
  init_at(chron, t0);
  push_att(chron, tc, 10);
  push_xyz(chron, tc, 10);
  CameraEvent ce;
  ce.acquisition_stamp = tc;
  ce.sequence = 7;
  ce.calibration_generation = 1;
  ce.event_id = 7;
  chron.admit_camera_event(ce, model);
  chron.advance_watermark(tc + 60 * kMs);
  ASSERT_TRUE(chron.last_camera_prior().has_value());
  const auto a = *chron.last_camera_prior();

  // Asynchronous: camera first, then nav, then frontier advance.
  NavigationLifecycle async = make_life();
  init_at(async, t0);
  CameraEvent ce2 = ce;
  ce2.event_id = 8;
  auto ar = async.admit_camera_event(ce2, model);
  EXPECT_EQ(ar.status, CameraPriorStatus::Pending);
  push_att(async, tc, 10);
  push_xyz(async, tc, 10);
  async.advance_watermark(tc + 60 * kMs);
  ASSERT_TRUE(async.last_camera_prior().has_value());
  const auto b = *async.last_camera_prior();

  ASSERT_EQ(a.status, CameraPriorStatus::Ok);
  ASSERT_EQ(b.status, CameraPriorStatus::Ok);
  EXPECT_EQ(a.prior_epoch, b.prior_epoch);
  EXPECT_LT(arma::norm(a.nav.x - b.nav.x), 1e-9);
  EXPECT_LT(max_abs_diff(a.P_RR, b.P_RR), 1e-9);
}

TEST(CameraTimePrior, PredictionPartitionProcessNoise)
{
  NamConfig cfg = test_cfg();
  // Match shipped process noise.
  EXPECT_DOUBLE_EQ(cfg.process_noise.sigma_accel, 4.0);
  EXPECT_DOUBLE_EQ(cfg.process_noise.sigma_alpha, 0.25);

  NavigationState nav;
  nav.set_quaternion(quat_identity());
  nav.set_position_world(v3(0, 0, 0));
  nav.set_velocity_world(v3(1.0, 0.0, 0.0));
  arma::mat P0 = arma::eye(kNavStateDim, kNavStateDim) * 0.01;
  ASSERT_TRUE(nam::normalize_quaternion_state_covariance(nav.x, P0));

  const double T = 0.128;  // 4 * 0.032
  struct Row
  {
    int parts;
    double sum_dt2;
    double tr_pos;
    double tr_vel;
    double mean_pos_err;
  };
  std::vector<Row> rows;

  auto propagate = [&](int parts) {
    NavigationFilter f(
      cfg.motion_config(), cfg.noise_config(), 8, cfg.visual_correction_config());
    ASSERT_TRUE(f.initialize(nav, P0));
    const double dt = T / parts;
    double sum_dt2 = 0.0;
    for (int i = 0; i < parts; ++i) {
      ASSERT_TRUE(f.predict(dt));
      sum_dt2 += dt * dt;
    }
    Row r;
    r.parts = parts;
    r.sum_dt2 = sum_dt2;
    const arma::mat P = f.covariance();
    r.tr_pos = P(7, 7) + P(8, 8) + P(9, 9);
    r.tr_vel = P(10, 10) + P(11, 11) + P(12, 12);
    r.mean_pos_err = arma::norm(f.state().position_world() - nav.position_world() -
                                nav.velocity_world() * T);
    // With λ=0, deterministic mean should match single-step closely.
    rows.push_back(r);
  };

  for (int n : {1, 2, 4}) {
    propagate(n);
  }
  // Unequal: 0.01 + 0.03 + 0.088
  {
    NavigationFilter f(
      cfg.motion_config(), cfg.noise_config(), 8, cfg.visual_correction_config());
    ASSERT_TRUE(f.initialize(nav, P0));
    ASSERT_TRUE(f.predict(0.01));
    ASSERT_TRUE(f.predict(0.03));
    ASSERT_TRUE(f.predict(0.088));
    Row r;
    r.parts = -3;
    r.sum_dt2 = 0.01 * 0.01 + 0.03 * 0.03 + 0.088 * 0.088;
    const arma::mat P = f.covariance();
    r.tr_pos = P(7, 7) + P(8, 8) + P(9, 9);
    r.tr_vel = P(10, 10) + P(11, 11) + P(12, 12);
    r.mean_pos_err = 0.0;
    rows.push_back(r);
  }

  // More partitions → smaller sum(dt²) → typically smaller velocity variance growth
  // under the existing discrete acceleration noise (Q_vv ~ σ_a² dt² per step).
  EXPECT_GT(rows[0].sum_dt2, rows[1].sum_dt2);
  EXPECT_GT(rows[1].sum_dt2, rows[2].sum_dt2);
  EXPECT_GT(rows[0].tr_vel, rows[2].tr_vel);

  const std::string path = artifacts_dir() + "/prediction_partition.csv";
  std::ofstream ofs(path);
  ASSERT_TRUE(ofs.good()) << path;
  ofs << "parts,sum_dt2,tr_pos,tr_vel,mean_pos_err\n";
  for (const auto & r : rows) {
    ofs << r.parts << "," << r.sum_dt2 << "," << r.tr_pos << "," << r.tr_vel << ","
        << r.mean_pos_err << "\n";
  }
}

TEST(CameraTimePrior, MatchedNavOnlyVsTemporaryVsCommitted)
{
  struct Summary
  {
    double final_pos_err = 0.0;
    std::uint64_t auth_preds = 0;
    int cam_ok = 0;
    int cam_tmp = 0;
    int cam_cmt = 0;
    double sum_dt2 = 0.0;
    bool ok = false;
  };

  auto run_strategy = [](CameraPriorMode mode, bool inject_camera) -> Summary {
    Summary s;
    NamConfig cfg = test_cfg();
    cfg.camera_time_prior.Camera_prior_mode =
      (mode == CameraPriorMode::Committed) ? 1 : 0;
    NavigationProcessor proc(cfg);
    if (proc.initialize(init_meas(), 0).status != ProcessorStatus::Accepted) {
      return s;
    }

    std::vector<double> pos_err;
    const double cam_hz = 31.25;
    const Timestamp cam_dt = static_cast<Timestamp>(std::llround(1e9 / cam_hz));
    Timestamp t = 0;
    Timestamp next_cam = cam_dt;
    CameraModelConfig model = cam();
    model.generation = 1;

    for (int k = 1; k <= 50; ++k) {
      t = static_cast<Timestamp>(k) * 20 * kMs;  // 50 Hz attitude
      while (inject_camera && next_cam <= t) {
        const auto pred_before = proc.diagnostics().successful_predictions;
        auto r = proc.request_camera_prior(next_cam, model, mode);
        if (r.ok()) {
          ++s.cam_ok;
          if (r.temporary_prediction) {
            ++s.cam_tmp;
          }
          if (r.committed_prediction) {
            ++s.cam_cmt;
            s.sum_dt2 += r.predict_dt_seconds * r.predict_dt_seconds;
          }
        }
        if (mode == CameraPriorMode::Temporary &&
            proc.diagnostics().successful_predictions != pred_before)
        {
          return s;
        }
        next_cam += cam_dt;
      }

      TimestampedAttitude att;
      att.stamp = t;
      att.q_WB = quat_identity();
      att.R_theta = eye3(0.01);
      auto pr = proc.process(att);
      if (!(pr.status == ProcessorStatus::Accepted ||
            pr.status == ProcessorStatus::Gated))
      {
        return s;
      }
      if (pr.predicted) {
        s.sum_dt2 += pr.predict_dt_seconds * pr.predict_dt_seconds;
      }
      pos_err.push_back(arma::norm(proc.state().position_world() - v3(1, 2, 3)));
    }

    s.final_pos_err = pos_err.back();
    s.auth_preds = proc.diagnostics().successful_predictions;
    s.ok = true;
    return s;
  };

  auto A = run_strategy(CameraPriorMode::Temporary, false);
  auto C = run_strategy(CameraPriorMode::Temporary, true);
  auto B = run_strategy(CameraPriorMode::Committed, true);
  ASSERT_TRUE(A.ok);
  ASSERT_TRUE(C.ok);
  ASSERT_TRUE(B.ok);

  // Temporary must match navigation-only authoritative prediction count.
  EXPECT_EQ(A.auth_preds, C.auth_preds);
  EXPECT_NEAR(A.final_pos_err, C.final_pos_err, 1e-12);
  EXPECT_GT(C.cam_ok, 0);
  EXPECT_GT(C.cam_tmp, 0);
  EXPECT_EQ(C.cam_cmt, 0);

  // Committed adds camera predictions.
  EXPECT_GT(B.auth_preds, A.auth_preds);
  EXPECT_GT(B.cam_cmt, 0);

  const std::string path = artifacts_dir() + "/matched_strategy_summary.csv";
  std::ofstream ofs(path);
  ASSERT_TRUE(ofs.good()) << path;
  ofs << "strategy,auth_preds,cam_ok,cam_tmp,cam_cmt,sum_dt2_auth,final_pos_err\n";
  ofs << "nav_only," << A.auth_preds << "," << A.cam_ok << "," << A.cam_tmp << ","
      << A.cam_cmt << "," << A.sum_dt2 << "," << A.final_pos_err << "\n";
  ofs << "temporary," << C.auth_preds << "," << C.cam_ok << "," << C.cam_tmp << ","
      << C.cam_cmt << "," << C.sum_dt2 << "," << C.final_pos_err << "\n";
  ofs << "committed," << B.auth_preds << "," << B.cam_ok << "," << B.cam_tmp << ","
      << B.cam_cmt << "," << B.sum_dt2 << "," << B.final_pos_err << "\n";
}

TEST(CameraTimePrior, ShippedFeatureConfigDefaults)
{
  const NamConfig c = NamConfig::ShippedDefaults();
  EXPECT_EQ(c.feature_management.Feature_target_active_tracks, 150);
  EXPECT_EQ(c.feature_management.Feature_replenishment_threshold, 100);
  EXPECT_EQ(c.feature_management.Feature_max_active_tracks, 200);
  EXPECT_EQ(c.camera_time_prior.Camera_prior_mode, 0);
  EXPECT_TRUE(c.camera_time_prior.Camera_prior_enable);
}

TEST(CameraTimePrior, ComputeCharacterization)
{
  NamConfig cfg = test_cfg();
  CameraModelConfig model = cam();
  model.generation = 1;

  std::ofstream ofs(artifacts_dir() + "/compute_camera_prior.csv");
  ASSERT_TRUE(ofs.good());
  ofs << "N,median_us,p95_us,max_us,samples\n";

  for (std::size_t N : {std::size_t{0}, std::size_t{25}, std::size_t{100}}) {
    NavigationFilter filt(
      cfg.motion_config(), cfg.noise_config(), 128, cfg.visual_correction_config());
    NavigationState nav;
    nav.set_quaternion(quat_identity());
    nav.set_position_world(v3(0, 0, 1));
    arma::mat P = arma::eye(kNavStateDim, kNavStateDim) * 0.05;
    ASSERT_TRUE(nam::normalize_quaternion_state_covariance(nav.x, P));
    ASSERT_TRUE(filt.initialize(nav, P));
    for (std::size_t i = 0; i < N; ++i) {
      ASSERT_EQ(
        filt.augment_landmark(
              static_cast<LandmarkId>(i + 1), v3(double(i), 0, 2),
              arma::zeros(filt.augmented_state().n_elem, 3), eye3(0.05))
          .status,
        LandmarkAugmentStatus::Accepted)
        << "N=" << N << " i=" << i;
    }

    std::vector<double> us;
    us.reserve(200);
    for (int k = 0; k < 200; ++k) {
      const auto t0 = std::chrono::steady_clock::now();
      arma::vec xt;
      arma::mat Pt;
      ASSERT_TRUE(filt.predict_temporary(0.032, xt, Pt));
      NavigationState ns;
      ns.x = xt.subvec(0, kNavStateDim - 1);
      nam::CameraPose pose;
      ASSERT_TRUE(nam::compute_camera_pose(ns, model, pose));
      const auto t1 = std::chrono::steady_clock::now();
      us.push_back(
        std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    std::sort(us.begin(), us.end());
    const double med = us[us.size() / 2];
    const double p95 = us[static_cast<std::size_t>(0.95 * (us.size() - 1))];
    const double mx = us.back();
    ofs << N << "," << med << "," << p95 << "," << mx << "," << us.size() << "\n";
    EXPECT_LT(med, 5000.0);  // desktop sanity ≪ 32 ms
  }
}
