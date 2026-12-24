// VMT-IMPL-A8b5b1: evidence-based confirmation of the current pose hypothesis.

#include "confirmation_evidence.hpp"
#include "marker_track_manager.hpp"
#include "nav_timestamp.hpp"
#include "quat_math.hpp"
#include "vmt_processor.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

using namespace vmt;

namespace
{

const MarkerIdentity kId{0, 7};
const Vec3d kMarker(0, 0, 0);
const Quatd kGood(1, 0, 0, 0);
const Quatd kMirror(std::cos(0.5), std::sin(0.5), 0, 0);  // 57 deg away

MapMarkerMeasurement meas(double t, const Vec3d & p, const Quatd & q, double rmse)
{
  MapMarkerMeasurement m;
  m.marker_id = kId.marker_id;
  m.stamp = seconds_to_timestamp(t);
  m.p_MA = p;
  m.q_MA = q;
  m.pose_valid = m.covariance_valid = true;
  cv::Matx<double, 7, 7> P = cv::Matx<double, 7, 7>::eye() * 1e-4;
  Vec3d po;
  Quatd qo;
  EXPECT_TRUE(
    DirectPoseEkf::normalize_state_covariance(p, q, P, po, qo, m.covariance));
  m.reprojection_rmse = rmse;
  m.projected_size_px = 40.0;
  m.status = MapTransformStatus::Ok;
  return m;
}

// Camera 10 m from the marker, moved sideways by view_deg as seen from it.
Vec3d camera(double view_deg)
{
  const double a = view_deg * CV_PI / 180.0;
  return Vec3d(10.0 * std::sin(a), 0, 10.0 * std::cos(a));
}

PoseCandidateSet single(double t, double rmse, double view_deg, const Quatd & q = kGood)
{
  PoseCandidateSet s;
  s.identity = kId;
  s.stamp = seconds_to_timestamp(t);
  s.candidates.push_back({0, meas(t, kMarker, q, rmse)});
  s.has_camera_position = true;
  s.camera_position = camera(view_deg);
  return s;
}

PoseCandidateSet pair(double t, double rmse_good, double rmse_mirror, double view_deg)
{
  PoseCandidateSet s = single(t, rmse_good, view_deg);
  s.candidates.push_back({1, meas(t, kMarker, kMirror, rmse_mirror)});
  return s;
}

struct Bank
{
  MarkerTrackManager mgr;
  explicit Bank(TrackManagerConfig c = {}) : mgr(c) {}
  ObservationProcessResult feed(const PoseCandidateSet & s)
  {
    ObservationProcessResult r;
    mgr.process_observation(s, r);
    return r;
  }
  const MarkerTrack & t() const {return *mgr.track(kId);}
  bool confirmed() const {return t().lifecycle == TrackLifecycle::Confirmed;}
};

// RMSE giving alternative^2 - selected^2 = margin when selected = 0.5 px.
double alt(double margin) {return std::sqrt(0.25 + margin);}

}  // namespace

TEST(VmtConfirmationEvidence, A_MinimumAcceptedCount)
{
  Bank b;
  b.feed(pair(0.0, 0.2, 2.0, 0));
  b.feed(pair(1.0, 0.2, 2.0, 20));
  EXPECT_FALSE(b.confirmed());  // everything but the count holds
  const auto c = check_confirmation(b.t().evidence, b.t().last_accepted_stamp, {});
  EXPECT_FALSE(c.accepted_ok);
  EXPECT_TRUE(c.duration_ok && c.fit_ok && c.strong_fit && c.viewpoint_ok);
  ASSERT_EQ(c.unsatisfied().size(), 1u);
  EXPECT_STREQ(c.unsatisfied()[0], "min_accepted");
  b.feed(pair(1.1, 0.2, 2.0, 20));
  EXPECT_TRUE(b.confirmed());
}

TEST(VmtConfirmationEvidence, B_MinimumDurationInclusive)
{
  Bank b;
  for (int i = 0; i < 5; ++i) {b.feed(pair(10.0 + 0.1 * i, 0.2, 2.0, 5.0 * i));}
  EXPECT_FALSE(b.confirmed());
  b.feed(pair(10.499, 0.2, 2.0, 20));
  EXPECT_FALSE(b.confirmed());
  b.feed(pair(10.5, 0.2, 2.0, 20));
  EXPECT_TRUE(b.confirmed());
  EXPECT_EQ(b.t().confirmed_stamp, seconds_to_timestamp(10.5));
}

TEST(VmtConfirmationEvidence, C_NegativeFitMarginBlocks)
{
  // The first frame favours the mirrored pose; later frames fit the good pose,
  // but the filter keeps selecting the candidate that agrees with its state.
  Bank b;
  b.feed(pair(0.0, 0.6, 0.5, 0));
  for (int i = 1; i < 60; ++i) {
    const auto r = b.feed(pair(0.05 * i, 0.2, 1.5, i));
    ASSERT_TRUE(r.observation_accepted);
    ASSERT_EQ(r.selected_set_index, 1);
  }
  EXPECT_LT(b.t().evidence.mean_fit_margin_px2(), 0.0);
  EXPECT_GT(b.t().evidence.max_viewpoint_deg, 50.0);
  EXPECT_FALSE(b.confirmed());

  // The historical rule confirmed exactly this sequence.
  TrackManagerConfig legacy;
  legacy.confirmation.policy = ConfirmationPolicy::LegacyCount;
  Bank old(legacy);
  old.feed(pair(0.0, 0.6, 0.5, 0));
  for (int i = 1; i < 3; ++i) {old.feed(pair(0.05 * i, 0.2, 1.5, i));}
  EXPECT_TRUE(old.confirmed());
  EXPECT_EQ(old.t().confirmation_path, ConfirmationPath::LegacyCount);
}

TEST(VmtConfirmationEvidence, D_StrongFitConfirmsStationaryCamera)
{
  Bank b;
  for (int i = 0; i <= 5; ++i) {b.feed(pair(0.1 * i, 0.5, alt(0.3), 0));}
  EXPECT_TRUE(b.confirmed());
  EXPECT_DOUBLE_EQ(b.t().evidence.max_viewpoint_deg, 0.0);
  EXPECT_EQ(b.t().confirmation_path, ConfirmationPath::StrongFit);
}

TEST(VmtConfirmationEvidence, E_F_WeakFitNeedsViewpoint)
{
  Bank b;
  for (int i = 0; i <= 20; ++i) {b.feed(pair(0.1 * i, 0.5, alt(0.1), 0.45 * i));}
  EXPECT_NEAR(b.t().evidence.max_viewpoint_deg, 9.0, 1e-3);
  EXPECT_FALSE(b.confirmed());
  b.feed(pair(2.1, 0.5, alt(0.1), 9.9));
  EXPECT_FALSE(b.confirmed());
  b.feed(pair(2.2, 0.5, alt(0.1), 10.5));  // > 5 cm further
  EXPECT_TRUE(b.confirmed());
  EXPECT_EQ(b.t().confirmation_path, ConfirmationPath::Viewpoint);
}

TEST(VmtConfirmationEvidence, ViewpointIsLargestNotLatestAndIgnoresAttitude)
{
  ConfirmationEvidence e;
  for (double a : {0.0, 12.0, 3.0}) {add_viewpoint(e, kMarker, camera(a));}
  EXPECT_NEAR(e.max_viewpoint_deg, 12.0, 1e-9);
  // Same position, any attitude: positions are the only input. Moving straight
  // towards the marker adds no angle either.
  ConfirmationEvidence s;
  for (double scale : {1.0, 1.0, 0.8, 0.5}) {
    add_viewpoint(s, kMarker, camera(0) * scale);
  }
  EXPECT_NEAR(s.max_viewpoint_deg, 0.0, 1e-9);
}

TEST(VmtConfirmationEvidence, DegenerateViewingDirections)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  ConfirmationEvidence e;
  add_viewpoint(e, kMarker, Vec3d(nan, 0, 0));
  add_viewpoint(e, Vec3d(0, nan, 0), camera(0));
  EXPECT_FALSE(e.has_first_camera);
  add_viewpoint(e, kMarker, camera(0));
  add_viewpoint(e, kMarker, kMarker);  // camera at the marker
  EXPECT_DOUBLE_EQ(e.max_viewpoint_deg, 0.0);
  add_viewpoint(e, kMarker, camera(11));
  EXPECT_NEAR(e.max_viewpoint_deg, 11.0, 1e-9);
}

TEST(VmtConfirmationEvidence, G_ClippingBoundsOneCorruptedFrame)
{
  // One 40 px alternative against a steady contradiction of -0.5 px^2.
  ConfirmationEvidence e;
  add_fit_pair(e, 0.5, 40.0, 1.0);
  EXPECT_DOUBLE_EQ(e.fit_margin_sum_px2, 1.0);
  for (int i = 0; i < 10; ++i) {add_fit_pair(e, alt(0.5), 0.5, 1.0);}
  EXPECT_NEAR(e.mean_fit_margin_px2(), (1.0 - 5.0) / 11.0, 1e-12);
  add_fit_pair(e, 40.0, 0.5, 1.0);  // symmetric
  EXPECT_NEAR(e.fit_margin_sum_px2, -5.0, 1e-12);
  add_fit_pair(e, 0.5, std::numeric_limits<double>::infinity(), 1.0);
  EXPECT_EQ(e.fit_pair_count, 12);  // non-finite is not evidence
}

TEST(VmtConfirmationEvidence, H_SingleCandidateGivesNoFitEvidence)
{
  Bank still;
  for (int i = 0; i <= 50; ++i) {still.feed(single(0.1 * i, 0.1, 0));}
  EXPECT_EQ(still.t().evidence.accepted_count, 51);
  EXPECT_EQ(still.t().evidence.fit_pair_count, 0);
  EXPECT_FALSE(still.confirmed());  // never through the strong-fit branch

  Bank moving;
  for (int i = 0; i <= 10; ++i) {moving.feed(single(0.1 * i, 0.1, 1.2 * i));}
  EXPECT_TRUE(moving.confirmed());
  EXPECT_EQ(moving.t().confirmation_path, ConfirmationPath::Viewpoint);

  // A measured zero has the same mean but is told apart by the pair count.
  ConfirmationEvidence zero;
  add_fit_pair(zero, 0.5, 0.5, 1.0);
  EXPECT_EQ(zero.fit_pair_count, 1);
  EXPECT_DOUBLE_EQ(zero.mean_fit_margin_px2(), 0.0);

  // Single-candidate frames do not dilute the mean of the measured ones.
  Bank mixed;
  for (int i = 0; i <= 9; ++i) {
    mixed.feed(i % 3 ? single(0.1 * i, 0.5, 0) : pair(0.1 * i, 0.5, alt(0.3), 0));
  }
  EXPECT_EQ(mixed.t().evidence.fit_pair_count, 4);
  EXPECT_NEAR(mixed.t().evidence.mean_fit_margin_px2(), 0.3, 1e-9);
  EXPECT_TRUE(mixed.confirmed());
}

TEST(VmtConfirmationEvidence, I_J_RejectedAndDuplicateAddNothing)
{
  Bank b;
  b.feed(pair(0.0, 0.5, alt(0.3), 0));
  b.feed(pair(0.1, 0.5, alt(0.3), 0));
  const ConfirmationEvidence before = b.t().evidence;

  auto far = pair(1.0, 0.1, 3.0, 30);
  for (auto & c : far.candidates) {c.measurement.p_MA = Vec3d(50, 0, 0);}
  EXPECT_TRUE(b.feed(far).observation_rejected);
  auto dup = pair(0.1, 0.1, 3.0, 30);
  EXPECT_EQ(b.feed(dup).status, ObservationProcessStatus::DuplicateObservation);

  EXPECT_EQ(b.t().rejected_measurement_count, 2);
  EXPECT_EQ(b.t().evidence.accepted_count, before.accepted_count);
  EXPECT_EQ(b.t().evidence.fit_pair_count, before.fit_pair_count);
  EXPECT_DOUBLE_EQ(b.t().evidence.fit_margin_sum_px2, before.fit_margin_sum_px2);
  EXPECT_DOUBLE_EQ(b.t().evidence.max_viewpoint_deg, 0.0);
  EXPECT_FALSE(b.confirmed());  // the rejected frame at 1.0 s adds no duration
}

// The replacement pose must not confirm on accepts of the abandoned one.
TEST(VmtConfirmationEvidence, K_L_RecoveryRestartsEvidenceKeepsLifetimeCounts)
{
  Bank b;
  // 20 accepts, > 0.5 s and > 10 deg for the mirrored pose; margin negative.
  b.feed(pair(0.0, 0.6, 0.5, 0));
  for (int i = 1; i < 20; ++i) {b.feed(pair(0.05 * i, 0.2, 1.5, i));}
  ASSERT_FALSE(b.confirmed());
  ASSERT_EQ(b.t().accepted_observation_count, 20);
  const Timestamp first = b.t().first_accepted_stamp;

  // Only the good pose is offered now: two rejections trigger recovery.
  EXPECT_TRUE(b.feed(single(1.0, 0.2, 20)).observation_rejected);
  ASSERT_TRUE(b.feed(single(1.05, 0.2, 21)).recovered);
  const MarkerTrack & t = b.t();
  EXPECT_FALSE(b.confirmed());
  EXPECT_EQ(t.evidence.accepted_count, 1);  // the recovery measurement itself
  EXPECT_EQ(t.evidence.start_stamp, t.last_accepted_stamp);
  EXPECT_DOUBLE_EQ(t.evidence.fit_margin_sum_px2, 0.0);
  EXPECT_EQ(t.evidence.fit_pair_count, 0);
  EXPECT_DOUBLE_EQ(t.evidence.max_viewpoint_deg, 0.0);
  EXPECT_EQ(t.consecutive_observation_rejects, 0);

  EXPECT_EQ(t.accepted_observation_count, 21);
  EXPECT_EQ(t.rejected_measurement_count, 2);
  EXPECT_EQ(t.recovery_count, 1);
  EXPECT_EQ(t.first_accepted_stamp, first);

  // It confirms on its own evidence, 0.5 s after the recovery.
  const double t0 = 1.05;
  for (int i = 1; i <= 9; ++i) {b.feed(pair(t0 + 0.05 * i, 0.2, 1.5, 23));}
  EXPECT_FALSE(b.confirmed());
  b.feed(pair(t0 + 0.5, 0.2, 1.5, 23));
  EXPECT_TRUE(b.confirmed());
  EXPECT_LT(2 * std::acos(std::min(1.0, std::abs(b.t().ekf.state().q.dot(kGood)))), 0.05);
}

TEST(VmtConfirmationEvidence, M_ExpirationThenFreshEvidence)
{
  TrackManagerConfig c;
  c.tentative_expiration_enabled = true;
  Bank b(c);
  b.feed(pair(0.0, 0.5, alt(0.3), 0));
  b.feed(pair(0.4, 0.5, alt(0.3), 9));
  ASSERT_EQ(b.mgr.expire_tentative_tracks(seconds_to_timestamp(5.4)).size(), 1u);
  b.feed(pair(5.4, 0.5, alt(0.3), 30));
  EXPECT_EQ(b.t().evidence.accepted_count, 1);
  EXPECT_EQ(b.t().evidence.start_stamp, seconds_to_timestamp(5.4));
  EXPECT_DOUBLE_EQ(b.t().evidence.max_viewpoint_deg, 0.0);
  EXPECT_FALSE(b.confirmed());
}

TEST(VmtConfirmationEvidence, N_ConfirmedPersistsAcrossGapsAndLaterEvidence)
{
  TrackManagerConfig c;
  c.tentative_expiration_enabled = true;
  Bank b(c);
  for (int i = 0; i <= 5; ++i) {b.feed(pair(0.1 * i, 0.5, alt(0.3), 0));}
  ASSERT_TRUE(b.confirmed());
  const Timestamp when = b.t().confirmed_stamp;
  EXPECT_TRUE(b.mgr.expire_tentative_tracks(seconds_to_timestamp(500)).empty());
  // Contradicting frames afterwards do not demote or re-stamp the track.
  for (int i = 0; i < 40; ++i) {b.feed(pair(500 + 0.1 * i, alt(0.5), 0.5, 0));}
  EXPECT_TRUE(b.confirmed());
  EXPECT_EQ(b.t().confirmed_stamp, when);
}

TEST(VmtConfirmationEvidence, O_ResetClearsEvidence)
{
  VmtProcessor p(make_provisional_processor_config());
  ObservationProcessResult r;
  for (int i = 0; i < 4; ++i) {
    p.tracks().process_observation(pair(10.0 + 0.1 * i, 0.2, 2.0, i), r);
  }
  ASSERT_EQ(p.tracks().track(kId)->evidence.accepted_count, 4);
  p.reset();  // called by the node on a simulation-clock reset
  EXPECT_FALSE(p.tracks().has_track(kId));
  p.tracks().process_observation(pair(0.1, 0.2, 2.0, 0), r);  // earlier clock
  EXPECT_EQ(p.tracks().track(kId)->evidence.accepted_count, 1);
  EXPECT_EQ(
    p.tracks().track(kId)->evidence.start_stamp, seconds_to_timestamp(0.1));
  EXPECT_EQ(p.tracks().track(kId)->lifecycle, TrackLifecycle::Tentative);
}

TEST(VmtConfirmationEvidence, P_QuaternionSignDoesNotMatter)
{
  Bank a, b;
  for (int i = 0; i <= 6; ++i) {
    auto s = pair(0.1 * i, 0.5, alt(0.2), 2.0 * i);
    a.feed(s);
    for (auto & c : s.candidates) {
      if (i % 2) {c.measurement = meas(0.1 * i, kMarker, -c.measurement.q_MA, c.measurement.reprojection_rmse);}
    }
    b.feed(s);
    EXPECT_EQ(a.confirmed(), b.confirmed());
    EXPECT_NEAR(
      a.t().evidence.mean_fit_margin_px2(), b.t().evidence.mean_fit_margin_px2(), 1e-12);
    EXPECT_NEAR(
      a.t().evidence.max_viewpoint_deg, b.t().evidence.max_viewpoint_deg, 1e-9);
  }
  EXPECT_TRUE(a.confirmed());
}

TEST(VmtConfirmationEvidence, LegacyFieldsDoNotAffectEvidencePolicy)
{
  TrackManagerConfig c;
  c.confirmation_accepted_count = 1;
  c.candidate_selection.require_disambiguation_if_init_ambiguous = false;
  Bank loose(c);
  loose.feed(pair(0.0, 0.5, alt(0.3), 0));
  EXPECT_FALSE(loose.confirmed());

  c.confirmation_accepted_count = 1000;
  c.candidate_selection.require_disambiguation_if_init_ambiguous = true;
  Bank strict(c);
  for (int i = 0; i <= 5; ++i) {strict.feed(pair(0.1 * i, 0.5, alt(0.3), 0));}
  EXPECT_TRUE(strict.t().init_was_ambiguous);
  EXPECT_FALSE(strict.t().has_disambiguating_accept);  // spread stays < 1 px
  EXPECT_TRUE(strict.confirmed());
}

TEST(VmtConfirmationEvidence, ConfigurationIsValidated)
{
  const ConfirmationConfig d;
  EXPECT_EQ(d.policy, ConfirmationPolicy::Evidence);
  EXPECT_EQ(d.min_accepted, 3);
  EXPECT_DOUBLE_EQ(d.min_duration_s, 0.5);
  EXPECT_DOUBLE_EQ(d.min_fit_margin_px2, 0.0);
  EXPECT_DOUBLE_EQ(d.strong_fit_margin_px2, 0.25);
  EXPECT_DOUBLE_EQ(d.min_viewpoint_deg, 10.0);
  EXPECT_DOUBLE_EQ(d.fit_clip_px2, 1.0);
  EXPECT_TRUE(validate_confirmation_config(d));

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto invalid = [](auto change) {
      ConfirmationConfig c;
      change(c);
      std::string why;
      return !validate_confirmation_config(c, &why) && why != "ok";
    };
  EXPECT_TRUE(invalid([](auto & c) {c.min_accepted = 0;}));
  EXPECT_TRUE(invalid([](auto & c) {c.min_duration_s = -0.1;}));
  EXPECT_TRUE(invalid([&](auto & c) {c.min_duration_s = nan;}));
  EXPECT_TRUE(invalid([](auto & c) {c.min_fit_margin_px2 = -0.1;}));
  EXPECT_TRUE(invalid([](auto & c) {c.fit_clip_px2 = 0;}));
  EXPECT_TRUE(invalid([](auto & c) {c.strong_fit_margin_px2 = 1.5;}));  // > clip
  EXPECT_TRUE(invalid([](auto & c) {c.min_fit_margin_px2 = 0.3;}));     // > strong
  EXPECT_TRUE(invalid([](auto & c) {c.min_viewpoint_deg = 0;}));
  EXPECT_TRUE(invalid([&](auto & c) {c.min_viewpoint_deg = nan;}));

  // An invalid configuration is reported by the processor and never confirms.
  auto pc = make_provisional_processor_config();
  pc.track_manager.confirmation.fit_clip_px2 = nan;
  VmtProcessor p(pc);
  FrameProcessResult fr;
  EXPECT_EQ(
    p.process_frame(cv::Mat(8, 8, CV_8UC1), 0, {}, {}, fr), FrameStatus::InvalidConfig);
  Bank b(pc.track_manager);
  for (int i = 0; i <= 9; ++i) {b.feed(pair(0.1 * i, 0.2, 2.0, 3 * i));}
  EXPECT_FALSE(b.confirmed());
}
