/**
 * NAM-QA-A1 — progressive filtered landmark initialization: filter bank,
 * orchestrator promotion (Policy A vs B), init-only lifecycle hook, config.
 */

#include "landmark_init_orchestrator.hpp"
#include "landmark_initialization.hpp"
#include "nam_config.hpp"
#include "navigation_filter.hpp"
#include "navigation_lifecycle.hpp"
#include "progressive_init.hpp"
#include "quaternion_math.hpp"
#include "visual_measurements.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

using namespace nam;  // NOLINT
using nam::visual::TrackId;

namespace
{

constexpr Timestamp kMs = 1000000LL;
constexpr Timestamp kT0 = 100000 * kMs;
constexpr Timestamp kStep = 100 * kMs;
constexpr TrackId kTrack = 7;

arma::vec::fixed<3> v3(double x, double y, double z)
{
  return arma::vec::fixed<3>({x, y, z});
}

NavigationState nav_at(const arma::vec::fixed<3> & p)
{
  NavigationState s;
  s.set_quaternion(quat_identity());
  s.set_position_world(p);
  return s;
}

CameraPoseRecord pose_record(
  Timestamp stamp, const NavigationState & nav, const CameraModelConfig & camera)
{
  CameraPoseRecord r;
  r.acquisition_stamp = stamp;
  r.calibration_generation = camera.generation;
  EXPECT_TRUE(compute_camera_pose(nav, camera, r.pose));
  return r;
}

TriangulationConfig triangulation_cfg()
{
  TriangulationConfig c;
  c.min_baseline_m = 0.1;
  c.min_parallax_rad = 0.01;
  return c;
}

// Depth uncertainty gate soft, so that each test exercises one condition.
ProgressiveInitConfig soft_cfg()
{
  ProgressiveInitConfig c;
  c.Progressive_init_enable = true;
  c.max_rel_depth_uncertainty = 1e6;
  return c;
}

// One static landmark seen from a camera moving along x at 10 m altitude.
struct BankFixture
{
  explicit BankFixture(const ProgressiveInitConfig & cfg = soft_cfg())
  : camera(make_default_slam_payload_camera_model())
  {
    bank.set_config(cfg);
    observe(kT0, 0.0);
  }

  void observe(Timestamp stamp, double x)
  {
    const NavigationState nav = nav_at(v3(x, 0.0, 10.0));
    EXPECT_TRUE(poses.insert(pose_record(stamp, nav, camera)));
    LandmarkProjection p;
    EXPECT_TRUE(project_landmark(nav, truth, camera, p));
    TriangulationView v;
    v.acquisition_stamp = stamp;
    v.calibration_generation = camera.generation;
    v.u = p.pixel(0);
    v.v = p.pixel(1);
    views.push_back(v);
  }

  TriangulationResult triangulate() const
  {
    return triangulate_candidate(views, poses, camera, triangulation_cfg());
  }

  ProgressiveInitStatus feed(const TriangulationResult & tri, Timestamp now)
  {
    return bank.update(kTrack, tri, poses, camera, views, now, &m_birth, &rec);
  }

  // Moves to x at stamp and feeds the resulting triangulation.
  ProgressiveInitStatus step(Timestamp stamp, double x)
  {
    observe(stamp, x);
    const auto tri = triangulate();
    EXPECT_EQ(tri.status, TriangulationStatus::Eligible);
    return feed(tri, stamp);
  }

  CameraModelConfig camera;
  arma::vec::fixed<3> truth = v3(0.8, 0.4, 0.5);
  CameraPoseHistory poses;
  std::vector<TriangulationView> views;
  ProgressiveInitBank bank;
  arma::vec::fixed<3> m_birth = arma::vec::fixed<3>(arma::fill::zeros);
  ProgressiveInitRecord rec;
};

}  // namespace

// --- Filter bank ---------------------------------------------------------

TEST(NamQaA1Bank, FirstEligibleIsNotReady)
{
  BankFixture f;
  // Parallax alone would already satisfy the filtered gate.
  EXPECT_EQ(f.step(kT0 + kStep, 1.0), ProgressiveInitStatus::Accumulating);
  EXPECT_GT(f.rec.alpha_f, f.bank.config().min_filtered_parallax_rad);
  EXPECT_EQ(f.rec.valid_count, 1);
  EXPECT_EQ(f.rec.anchor_stamp, kT0);
  EXPECT_NEAR(arma::norm(f.rec.d_a), 1.0, 1e-12);
  EXPECT_NEAR(f.rec.rho_f, arma::norm(f.truth - f.rec.c_a), 1e-3);
}

TEST(NamQaA1Bank, ReadyAfterNovelSamplesAndSpan)
{
  BankFixture f;
  EXPECT_EQ(f.step(kT0 + 1 * kStep, 1.0), ProgressiveInitStatus::Accumulating);
  EXPECT_EQ(f.step(kT0 + 2 * kStep, 1.2), ProgressiveInitStatus::Accumulating);
  // Three estimates, but only 0.2 s of the required 0.25 s.
  EXPECT_EQ(f.step(kT0 + 3 * kStep, 1.4), ProgressiveInitStatus::Accumulating);
  EXPECT_EQ(f.rec.valid_count, 3);
  EXPECT_EQ(f.step(kT0 + 4 * kStep, 1.6), ProgressiveInitStatus::Ready);
  EXPECT_EQ(f.rec.valid_count, 4);
  EXPECT_LT(arma::norm(f.m_birth - (f.rec.c_a + f.rec.rho_f * f.rec.d_a)), 1e-12);
  EXPECT_LT(arma::norm(f.m_birth - f.truth), 1e-2);
}

TEST(NamQaA1Bank, FilterFollowsElapsedTime)
{
  BankFixture f;
  f.step(kT0 + kStep, 1.0);
  const double rho0 = f.rec.rho_f;
  const double alpha0 = f.rec.alpha_f;
  f.observe(kT0 + 3 * kStep, 1.4);
  auto tri = f.triangulate();
  tri.position_world = f.rec.c_a + 1.2 * rho0 * f.rec.d_a;
  f.feed(tri, kT0 + 3 * kStep);
  const double beta = 1.0 - std::exp(-0.2 / 0.35);
  EXPECT_NEAR(f.rec.rho_f, rho0 * (1.0 + 0.2 * beta), 1e-9);
  EXPECT_NEAR(f.rec.alpha_f, alpha0 + beta * (tri.parallax_rad - alpha0), 1e-12);
  EXPECT_NEAR(f.rec.rel_dev_f, 0.2 * beta, 1e-9);
}

TEST(NamQaA1Bank, InvalidSamplesKeepFiltersThenDropRecord)
{
  BankFixture f;
  f.step(kT0 + kStep, 1.0);
  const ProgressiveInitRecord before = f.rec;
  const Timestamp now = kT0 + 2 * kStep;
  f.observe(now, 1.2);
  const auto good = f.triangulate();

  std::vector<TriangulationResult> bad(4, good);
  bad[0].status = TriangulationStatus::InvalidDepth;
  bad[1].position_world(1) = std::numeric_limits<double>::quiet_NaN();
  bad[2].position_world = before.c_a - before.d_a;  // behind the anchor
  bad[3].depth_current_m = -1.0;
  for (const auto & tri : bad) {
    EXPECT_EQ(f.feed(tri, now), ProgressiveInitStatus::RejectedInvalid);
  }
  auto other_cal = f.views;
  other_cal.back().calibration_generation += 1;
  EXPECT_EQ(
    f.bank.update(kTrack, good, f.poses, f.camera, other_cal, now),
    ProgressiveInitStatus::RejectedInvalid);
  EXPECT_EQ(f.feed(good, kT0), ProgressiveInitStatus::RejectedInvalid);  // back in time

  const ProgressiveInitRecord * r = f.bank.find(kTrack);
  ASSERT_NE(r, nullptr);
  EXPECT_EQ(r->rho_f, before.rho_f);
  EXPECT_EQ(r->alpha_f, before.alpha_f);
  EXPECT_EQ(r->rel_dev_f, before.rel_dev_f);
  EXPECT_EQ(r->valid_count, before.valid_count);
  EXPECT_EQ(r->last_valid, before.last_valid);
  EXPECT_EQ(r->consecutive_invalid, 6);

  // A valid sample ends the run of failures.
  f.feed(good, now);
  EXPECT_EQ(f.rec.consecutive_invalid, 0);
  EXPECT_EQ(f.rec.valid_count, 2);
  for (int i = 0; i < ProgressiveInitBank::kMaxConsecutiveInvalid; ++i) {
    EXPECT_NE(f.bank.find(kTrack), nullptr);
    f.feed(bad[0], now);
  }
  EXPECT_EQ(f.bank.find(kTrack), nullptr);
}

TEST(NamQaA1Bank, SamplesWithoutNoveltyDoNotCount)
{
  BankFixture f;
  f.step(kT0 + kStep, 1.0);
  const auto tri = f.triangulate();
  EXPECT_EQ(f.feed(tri, kT0 + kStep), ProgressiveInitStatus::Accumulating);
  // Hovering: time passes, geometry does not change.
  for (int i = 2; i < 12; ++i) {
    EXPECT_EQ(f.step(kT0 + i * kStep, 1.0), ProgressiveInitStatus::Accumulating);
  }
  EXPECT_EQ(f.rec.valid_count, 1);
  EXPECT_EQ(f.rec.last_valid, kT0 + kStep);
}

TEST(NamQaA1Bank, UnstableDepthIsNotPromoted)
{
  BankFixture f;
  ProgressiveInitStatus st = ProgressiveInitStatus::Accumulating;
  for (int i = 1; i <= 8; ++i) {
    const Timestamp now = kT0 + i * kStep;
    f.observe(now, 0.8 + 0.2 * i);
    auto tri = f.triangulate();
    const arma::vec::fixed<3> d = f.truth - v3(0.0, 0.0, 10.0);
    tri.position_world = f.truth + (i % 2 == 0 ? 1.5 : 0.0) * d;
    st = f.feed(tri, now);
    EXPECT_NE(st, ProgressiveInitStatus::Ready);
  }
  EXPECT_EQ(st, ProgressiveInitStatus::RejectedUnstable);
}

TEST(NamQaA1Bank, DepthUncertaintyGate)
{
  // sigma_depth 1 m at ~9.5 m range needs sin(alpha_f) > ~0.105.
  auto cfg = soft_cfg();
  cfg.max_rel_depth_uncertainty = 1.0;
  BankFixture f(cfg);
  bool withheld = false;
  bool ready = false;
  for (int i = 1; i <= 20 && !ready; ++i) {
    const auto st = f.step(kT0 + i * kStep, 0.4 + 0.1 * i);
    if (st == ProgressiveInitStatus::RejectedInsufficient &&
        f.rec.alpha_f >= cfg.min_filtered_parallax_rad)
    {
      withheld = true;
    }
    ready = st == ProgressiveInitStatus::Ready;
  }
  EXPECT_TRUE(withheld);
  ASSERT_TRUE(ready);
  EXPECT_GE(std::sin(f.rec.alpha_f) * f.rec.rho_f, 1.0);
}

TEST(NamQaA1Bank, AnchorSurvivesPoseHistoryAndPrune)
{
  BankFixture f;
  f.step(kT0 + kStep, 1.0);
  const arma::vec::fixed<3> c_a = f.rec.c_a;
  // The birth pose is gone; later views restart from a newer one.
  f.views.erase(f.views.begin());
  f.poses = CameraPoseHistory();
  f.poses.insert(pose_record(kT0 + kStep, nav_at(v3(1.0, 0.0, 10.0)), f.camera));
  f.step(kT0 + 2 * kStep, 1.5);
  EXPECT_EQ(f.rec.valid_count, 2);
  EXPECT_EQ(f.rec.anchor_stamp, kT0);
  EXPECT_EQ(arma::norm(f.rec.c_a - c_a), 0.0);

  f.bank.prune_to_active({kTrack, 99});
  EXPECT_EQ(f.bank.size(), 1u);
  f.bank.prune_to_active({99});
  EXPECT_EQ(f.bank.size(), 0u);
}

// --- Orchestrator --------------------------------------------------------

namespace
{

// Candidate tracks followed over a moving camera, one frame per kStep.
struct TrackFixture
{
  explicit TrackFixture(std::size_t n = 3)
  : camera(make_default_slam_payload_camera_model()),
    filter(MotionModelConfig{}, AccelerationNoiseConfig{}, 20)
  {
    cfg.Landmark_init_enable = true;
    cfg.triangulation = triangulation_cfg();
    cfg.progressive = soft_cfg();
    bank.set_config(cfg.progressive);
    for (std::size_t i = 0; i < n; ++i) {
      truth.push_back(v3(0.8 * static_cast<double>(i) - 0.5, -0.6, 0.5));
    }
    std::vector<visual::DetectedFeature> det;
    for (const auto & px : pixels(0)) {
      visual::DetectedFeature d;
      d.u = px(0);
      d.v = px(1);
      det.push_back(d);
    }
    ids = registry.admit_detections(det, kT0, camera.generation, camera.optical_frame);
    registry.promote_new_tracks();
    EXPECT_TRUE(poses.insert(pose_record(kT0, nav(0), camera)));
  }

  NavigationState nav(int frame) const
  {
    NavigationState s =
      nav_at(v3(frame == 0 ? 0.0 : 0.8 + 0.2 * frame, 0.0, 10.0));
    s.set_velocity_world(v3(v_horizontal_mps, 0.0, 0.0));
    s.set_omega_body(omega_body_radps);
    return s;
  }

  double v_horizontal_mps{2.0};  // default above any QA-A1b gate under test
  arma::vec::fixed<3> omega_body_radps = {0.0, 0.0, 0.0};

  std::vector<arma::vec::fixed<2>> pixels(int frame) const
  {
    std::vector<arma::vec::fixed<2>> out;
    for (const auto & m : truth) {
      LandmarkProjection p;
      EXPECT_TRUE(project_landmark(nav(frame), m, camera, p));
      out.push_back(p.pixel);
    }
    return out;
  }

  std::size_t run_frame(int frame, bool with_bank = true)
  {
    const Timestamp stamp = kT0 + frame * kStep;
    EXPECT_TRUE(poses.insert(pose_record(stamp, nav(frame), camera)));
    const auto prev = pixels(frame - 1);
    const auto curr = pixels(frame);
    visual::TrackingBatchResult batch;
    for (std::size_t i = 0; i < ids.size(); ++i) {
      visual::FeatureTrackingResult r;
      r.id = ids[i];
      r.u_prev = prev[i](0);
      r.v_prev = prev[i](1);
      r.u_curr = curr[i](0);
      r.v_curr = curr[i](1);
      r.reason = visual::TrackingRejectionReason::Accepted;
      batch.features.push_back(r);
    }
    registry.apply_tracking_results(batch, stamp, camera.generation);
    if (filter.landmark_count() == 0) {
      filter = NavigationFilter(MotionModelConfig{}, AccelerationNoiseConfig{}, 20);
      EXPECT_TRUE(
        filter.initialize(nav(frame), arma::eye(kNavStateDim, kNavStateDim) * 0.02));
    }
    births.clear();
    return run_autonomous_landmark_initialization(
      filter, registry, poses, camera, stamp, cfg, next_id, diag, nullptr, nullptr,
      with_bank ? &bank : nullptr, &births);
  }

  CameraModelConfig camera;
  NavigationFilter filter;
  visual::CandidateTrackRegistry registry;
  CameraPoseHistory poses;
  LandmarkInitializationConfig cfg;
  ProgressiveInitBank bank;
  std::vector<arma::vec::fixed<3>> truth;
  std::vector<TrackId> ids;
  LandmarkId next_id = 1;
  LandmarkInitDiagnostics diag;
  std::vector<LandmarkBirthTelemetry> births;
};

}  // namespace

TEST(NamQaA1Orchestrator, FilteredBirthAfterAccumulation)
{
  TrackFixture f;
  for (int k = 1; k <= 3; ++k) {
    EXPECT_EQ(f.run_frame(k), 0u) << k;
    EXPECT_EQ(f.filter.landmark_count(), 0u);
  }
  EXPECT_EQ(f.bank.size(), 3u);
  EXPECT_EQ(f.diag.attempts, 9u);
  EXPECT_EQ(f.diag.rejected_other + f.diag.rejected_parallax, 0u);
  EXPECT_EQ(f.next_id, 1u);

  EXPECT_EQ(f.run_frame(4), 3u);
  ASSERT_EQ(f.births.size(), 3u);
  EXPECT_EQ(f.bank.size(), 0u);
  for (std::size_t i = 0; i < 3; ++i) {
    const auto & b = f.births[i];
    EXPECT_EQ(b.track_id, f.ids[i]);
    EXPECT_EQ(b.stamp, kT0 + 4 * kStep);
    EXPECT_EQ(b.valid_count, 4);
    EXPECT_LT(b.alpha_filtered, b.parallax_raw_rad);  // lags the growing raw value
    const auto pos = f.filter.landmark_position(b.landmark_id);
    ASSERT_TRUE(pos.has_value());
    EXPECT_EQ(arma::norm(*pos - b.position), 0.0);
    EXPECT_LT(arma::norm(*pos - f.truth[i]), 1e-2);
    LandmarkProjection p;
    ASSERT_TRUE(project_landmark(f.filter.state(), *pos, f.camera, p));
    EXPECT_NEAR(b.depth_current_m, p.m_C(2), 1e-9);
  }
}

TEST(NamQaA1Orchestrator, FullBirthQuotaKeepsFiltering)
{
  TrackFixture f;
  f.cfg.max_grouped_births_per_frame = 1;
  for (int k = 1; k <= 3; ++k) {
    f.run_frame(k);
  }
  EXPECT_EQ(f.run_frame(4), 1u);
  // The two deferred candidates also received the sample of this frame.
  ASSERT_EQ(f.bank.size(), 2u);
  EXPECT_EQ(f.bank.find(f.ids[1])->valid_count, 4);
  EXPECT_EQ(f.bank.find(f.ids[2])->valid_count, 4);

  // Filter updates stay within the attempt budget.
  TrackFixture g;
  g.cfg.max_init_attempts_per_frame = 2;
  g.run_frame(1);
  EXPECT_EQ(g.diag.attempts, 2u);
  EXPECT_EQ(g.bank.size(), 2u);
}

TEST(NamQaA1Orchestrator, VelocityGateDefersWithoutResettingBank)
{
  TrackFixture f;
  f.cfg.Landmark_init_min_velocity_mps = 1.0;
  f.v_horizontal_mps = 0.2;  // below gate
  for (int k = 1; k <= 4; ++k) {
    EXPECT_EQ(f.run_frame(k), 0u) << k;
  }
  EXPECT_EQ(f.filter.landmark_count(), 0u);
  EXPECT_EQ(f.bank.size(), 3u);
  EXPECT_GT(f.diag.velocity_deferred, 0u);
  // Filters kept accumulating while deferred.
  EXPECT_GE(f.bank.find(f.ids[0])->valid_count, 3);

  // Gate disabled → promotion resumes on a fresh Ready evaluation.
  f.cfg.Landmark_init_min_velocity_mps = 0.0;
  f.diag = {};
  EXPECT_EQ(f.run_frame(5), 3u);
  EXPECT_EQ(f.diag.velocity_deferred, 0u);
  EXPECT_EQ(f.filter.landmark_count(), 3u);
}

TEST(NamQaA1Orchestrator, VelocityGateAllowsPromotionAboveThreshold)
{
  TrackFixture f;
  f.cfg.Landmark_init_min_velocity_mps = 1.0;
  f.v_horizontal_mps = 1.5;
  for (int k = 1; k <= 3; ++k) {
    EXPECT_EQ(f.run_frame(k), 0u);
  }
  EXPECT_EQ(f.run_frame(4), 3u);
  EXPECT_EQ(f.diag.velocity_deferred, 0u);
  ASSERT_FALSE(f.births.empty());
  EXPECT_NEAR(f.births[0].v_horizontal_mps, 1.5, 1e-9);
}

TEST(NamQaA1Orchestrator, VelocityGateZeroDisables)
{
  TrackFixture f;
  f.cfg.Landmark_init_min_velocity_mps = 0.0;
  f.v_horizontal_mps = 0.0;
  for (int k = 1; k <= 3; ++k) {
    f.run_frame(k);
  }
  EXPECT_EQ(f.run_frame(4), 3u);
}

TEST(NamQaA1cOrchestrator, TiltRateGateDefersWithoutResettingBank)
{
  TrackFixture f;
  f.cfg.Landmark_init_max_tilt_rate_radps = 0.05;
  f.omega_body_radps = {0.04, 0.04, 0.0};  // √(0.04²+0.04²)≈0.0566 > 0.05
  for (int k = 1; k <= 4; ++k) {
    EXPECT_EQ(f.run_frame(k), 0u) << k;
  }
  EXPECT_EQ(f.filter.landmark_count(), 0u);
  EXPECT_EQ(f.bank.size(), 3u);
  EXPECT_GT(f.diag.tilt_rate_deferred, 0u);
  EXPECT_GE(f.bank.find(f.ids[0])->valid_count, 3);

  f.cfg.Landmark_init_max_tilt_rate_radps = 0.0;
  f.diag = {};
  EXPECT_EQ(f.run_frame(5), 3u);
  EXPECT_EQ(f.diag.tilt_rate_deferred, 0u);
}

TEST(NamQaA1cOrchestrator, TiltRateGateAllowsBelowThreshold)
{
  TrackFixture f;
  f.cfg.Landmark_init_max_tilt_rate_radps = 0.05;
  f.omega_body_radps = {0.02, 0.02, 0.5};  // tilt≈0.028; yaw ignored
  for (int k = 1; k <= 3; ++k) {
    EXPECT_EQ(f.run_frame(k), 0u);
  }
  EXPECT_EQ(f.run_frame(4), 3u);
  EXPECT_EQ(f.diag.tilt_rate_deferred, 0u);
  ASSERT_FALSE(f.births.empty());
  EXPECT_NEAR(f.births[0].tilt_rate_radps, std::sqrt(0.0008), 1e-9);
}

TEST(NamQaA1Orchestrator, PolicyAUnchangedWhenOff)
{
  // Disabled by configuration, or enabled without a bank.
  for (const bool disabled : {true, false}) {
    TrackFixture f;
    f.cfg.progressive.Progressive_init_enable = !disabled;
    EXPECT_EQ(f.run_frame(1, disabled), 3u);
    EXPECT_EQ(f.bank.size(), 0u);
    ASSERT_EQ(f.births.size(), 3u);

    LandmarkInitCandidate cand;
    cand.proposed_id = 50;
    for (const auto & obs : f.registry.find_mapped(f.ids[0])->history) {
      TriangulationView v;
      v.acquisition_stamp = obs.acquisition_stamp;
      v.calibration_generation = obs.calibration_generation;
      v.u = obs.u;
      v.v = obs.v;
      cand.views.push_back(v);
    }
    const auto prod = evaluate_landmark_initialization(
      cand, f.poses, f.filter.augmented_covariance(), f.filter.state(), f.camera, f.cfg);
    ASSERT_EQ(prod.status, TriangulationStatus::Eligible);
    EXPECT_EQ(arma::norm(f.births[0].position - prod.position_world), 0.0);
    EXPECT_TRUE(std::isnan(f.births[0].rho_filtered));
    EXPECT_EQ(f.births[0].valid_count, 0);
  }
}

// --- Lifecycle: initialization without visual corrections -----------------

TEST(NamQaA1Lifecycle, InitOnlyStillInvokesAfterVisual)
{
  struct Calls
  {
    int after = 0;
    Timestamp stamp = 0;
  };
  for (const bool init_enable : {true, false}) {
    NamConfig c = NamConfig::ShippedDefaults();
    c.lifecycle.Initialization_mode = 0;
    c.lifecycle.Position_initialization_mode = 0;
    c.lifecycle.Initialization_sync_tolerance_ms = 50.0;
    c.camera_time_prior.Camera_prior_enable = true;
    c.visual_measurement.Visual_correction_enable = false;
    c.landmark_initialization.Landmark_init_enable = init_enable;
    ASSERT_TRUE(c.is_valid());
    NavigationLifecycle life(c);
    Calls calls;
    life.set_visual_frame_hooks(
      nullptr, nullptr, &calls,
      [](void * ctx, Timestamp stamp, std::uint64_t) {
        ++static_cast<Calls *>(ctx)->after;
        static_cast<Calls *>(ctx)->stamp = stamp;
      });

    std::uint64_t obs = 0;
    for (const Timestamp t : {kT0 - 20 * kMs, kT0}) {
      TimestampedAttitude a;
      a.stamp = t;
      a.q_WB = quat_identity();
      a.R_theta = arma::eye<arma::mat>(3, 3) * 0.01;
      a.identity = MeasurementIdentity{1, ++obs};
      life.submit(a);
      TimestampedPositionXyz p;
      p.stamp = t;
      p.z_xyz = v3(0.0, 0.0, 10.0);
      p.R_xyz = arma::eye<arma::mat>(3, 3) * 0.25;
      p.identity = MeasurementIdentity{1, ++obs};
      life.submit(p);
    }
    life.flush();
    ASSERT_EQ(life.request_activation().status, ActivationRequestStatus::InitializedNow);
    CameraModelConfig cam = make_default_slam_payload_camera_model();
    cam.generation = 1;
    (void)life.request_camera_prior_direct(kT0, cam);

    life.admit_visual_frame_opportunity(kT0 + 10 * kMs, 1);
    life.advance_watermark(kT0 + 20 * kMs);
    EXPECT_EQ(calls.after, init_enable ? 1 : 0);
    if (init_enable) {
      EXPECT_EQ(calls.stamp, kT0 + 10 * kMs);
    }
    EXPECT_EQ(life.diagnostics().estimator_cycle.visual_frames_corrected, 0u);
  }
}

// --- Configuration -------------------------------------------------------

TEST(NamQaA1Config, BaselineDefaultsMappedAndValidated)
{
  // NAM-QA-BASELINE: progressive + A1c/A2a gates are shipped defaults.
  LandmarkInitializationFileConfig file;
  EXPECT_TRUE(file.Landmark_init_progressive_enable);
  EXPECT_EQ(file.Landmark_init_min_velocity_mps, 0.0);
  EXPECT_EQ(file.Landmark_init_max_tilt_rate_radps, 0.03);
  EXPECT_EQ(file.Landmark_init_max_epipolar_sin, 0.035);
  EXPECT_EQ(file.Landmark_init_min_epipolar_baseline_m, 0.05);
  EXPECT_EQ(file.Landmark_init_max_pair_depth_rel, 0.0);
  EXPECT_EQ(file.Landmark_init_min_baseline_m, 0.12);
  EXPECT_EQ(file.Landmark_init_max_reproj_px, 5.0);
  EXPECT_TRUE(file.is_valid());
  const ProgressiveInitConfig d;
  const ProgressiveInitConfig m = file.to_init_config().progressive;
  EXPECT_TRUE(m.Progressive_init_enable);
  EXPECT_EQ(m.min_valid_estimates, d.min_valid_estimates);
  EXPECT_EQ(m.min_filter_span_s, d.min_filter_span_s);
  EXPECT_EQ(m.min_filtered_parallax_rad, d.min_filtered_parallax_rad);
  EXPECT_EQ(m.max_rel_depth_deviation, d.max_rel_depth_deviation);
  EXPECT_EQ(m.max_rel_depth_uncertainty, d.max_rel_depth_uncertainty);
  EXPECT_NEAR(m.min_filtered_parallax_rad, 0.045, 1e-15);
  EXPECT_NEAR(m.max_rel_depth_deviation, 0.25, 1e-15);
  EXPECT_NEAR(m.max_rel_depth_uncertainty, 5.0, 1e-15);
  EXPECT_EQ(file.to_init_config().Landmark_init_min_velocity_mps, 0.0);
  EXPECT_EQ(file.to_init_config().triangulation.max_epipolar_sin, 0.035);

  file.Landmark_init_sigma_depth = 2.5;
  file.Landmark_init_max_depth_m = 80.0;
  EXPECT_TRUE(file.to_init_config().progressive.Progressive_init_enable);
  EXPECT_EQ(file.to_init_config().progressive.sigma_depth_m, 2.5);
  EXPECT_EQ(file.to_init_config().progressive.max_depth_m, 80.0);

  // Disabled / historical configs remain supported.
  file.Landmark_init_progressive_enable = false;
  file.Landmark_init_max_tilt_rate_radps = 0.0;
  file.Landmark_init_max_epipolar_sin = 0.0;
  EXPECT_TRUE(file.is_valid());
  EXPECT_FALSE(file.to_init_config().progressive.Progressive_init_enable);
  EXPECT_EQ(file.to_init_config().triangulation.max_epipolar_sin, 0.0);

  using F = LandmarkInitializationFileConfig;
  const auto rejected = [](auto && mutate) {
      F c;
      mutate(c);
      return !c.is_valid();
    };
  EXPECT_TRUE(rejected([](F & c) {c.Landmark_init_min_valid_estimates = 1;}));
  EXPECT_TRUE(rejected([](F & c) {c.Landmark_init_min_filter_span_s = -0.1;}));
  EXPECT_TRUE(rejected([](F & c) {c.Landmark_init_parallax_tau_s = 0.0;}));
  EXPECT_TRUE(rejected([](F & c) {c.Landmark_init_depth_tau_s = std::nan("");}));
  EXPECT_TRUE(rejected([](F & c) {c.Landmark_init_max_rel_depth_deviation = 0.0;}));
  EXPECT_TRUE(rejected([](F & c) {c.Landmark_init_min_new_baseline_m = -1.0;}));
  EXPECT_TRUE(rejected([](F & c) {c.Landmark_init_max_rel_depth_uncertainty = 0.0;}));
  EXPECT_TRUE(rejected([](F & c) {c.Landmark_init_min_velocity_mps = -0.1;}));
  EXPECT_FALSE(rejected([](F & c) {c.Landmark_init_min_velocity_mps = 1.0;}));
  EXPECT_TRUE(rejected([](F & c) {c.Landmark_init_max_tilt_rate_radps = -0.01;}));
  EXPECT_FALSE(rejected([](F & c) {c.Landmark_init_max_tilt_rate_radps = 0.05;}));
  EXPECT_TRUE(rejected([](F & c) {c.Landmark_init_max_epipolar_sin = -0.01;}));
}
