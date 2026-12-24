// Planar ambiguity handling, candidate ranking and gating (VMT-IMPL-A6b).

#include "camera_calibration.hpp"
#include "camera_extrinsics.hpp"
#include "camera_pose_query.hpp"
#include "candidate_selector.hpp"
#include "direct_pose_ekf.hpp"
#include "map_pose_transform.hpp"
#include "marker_geometry.hpp"
#include "marker_track_manager.hpp"
#include "pnp_covariance.hpp"
#include "pose_candidate_set.hpp"
#include "quat_math.hpp"
#include "rodrigues_quat.hpp"
#include "square_marker_pnp.hpp"

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <random>
#include <string>
#include <vector>

using namespace vmt;

namespace
{

#ifdef VMT_EVIDENCE_DIR
std::string evidence_path(const std::string & name)
{
  return std::string(VMT_EVIDENCE_DIR) + "/" + name;
}
#else
std::string evidence_path(const std::string & name) { return name; }
#endif

constexpr int kDict = cv::aruco::DICT_4X4_50;

Quatd quat_from_axis_angle(const Vec3d & axis, double angle_rad)
{
  const double n =
    std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  const double inv = 1.0 / n;
  const double s = std::sin(0.5 * angle_rad);
  const double c = std::cos(0.5 * angle_rad);
  return Quatd(c, axis[0] * inv * s, axis[1] * inv * s, axis[2] * inv * s);
}

double quat_angle_deg(const Quatd & a, const Quatd & b)
{
  Quatd aa;
  Quatd bb;
  EXPECT_TRUE(quat_normalize(a, aa));
  EXPECT_TRUE(quat_normalize(b, bb));
  bb = quat_align_sign(bb, aa);
  const double dot = std::max(
    -1.0,
    std::min(
      1.0,
      aa[0] * bb[0] + aa[1] * bb[1] + aa[2] * bb[2] + aa[3] * bb[3]));
  return 2.0 * std::acos(dot) * 180.0 / CV_PI;
}

cv::Matx<double, 7, 7> make_P(
  const Quatd & q, double pos_var = 0.01, double ang_var = 0.002)
{
  cv::Matx<double, 7, 7> A = cv::Matx<double, 7, 7>::zeros();
  for (int i = 0; i < 3; ++i) {
    A(i, i) = std::sqrt(pos_var);
  }
  for (int i = 3; i < 7; ++i) {
    A(i, i) = std::sqrt(ang_var);
  }
  cv::Matx<double, 7, 7> P = A * A.t();
  for (int i = 0; i < 7; ++i) {
    P(i, i) += 1e-12;
  }
  Vec3d p0(0, 0, 0);
  Vec3d po;
  Quatd qo;
  cv::Matx<double, 7, 7> Pn;
  EXPECT_TRUE(
    DirectPoseEkf::normalize_state_covariance(p0, q, P, po, qo, Pn));
  return Pn;
}

MapMarkerMeasurement make_m(
  int id, Timestamp stamp, const Vec3d & p, const Quatd & q,
  double rmse, double pos_var = 0.01, double ang_var = 0.002)
{
  MapMarkerMeasurement m;
  m.marker_id = id;
  m.stamp = stamp;
  m.p_MA = p;
  EXPECT_TRUE(quat_normalize(q, m.q_MA));
  m.pose_valid = true;
  m.covariance_valid = true;
  m.covariance = make_P(m.q_MA, pos_var, ang_var);
  m.reprojection_rmse = rmse;
  m.projected_size_px = 40.0;
  m.status = MapTransformStatus::Ok;
  return m;
}

PoseCandidateSet make_set(
  int id, Timestamp stamp,
  const std::vector<MapMarkerMeasurement> & ms)
{
  PoseCandidateSet set;
  set.identity = MarkerIdentity{kDict, id};
  set.stamp = stamp;
  for (std::size_t i = 0; i < ms.size(); ++i) {
    PoseCandidateItem item;
    item.candidate_index = static_cast<int>(i);
    item.measurement = ms[i];
    item.measurement.marker_id = id;
    item.measurement.stamp = stamp;
    set.candidates.push_back(item);
  }
  return set;
}

MarkerIdentity id_of(int mid) { return MarkerIdentity{kDict, mid}; }

}  // namespace

TEST(VmtCandidateSelection, A_UnknownMarkerInit)
{
  MarkerTrackManager mgr;
  const Timestamp t0 = seconds_to_timestamp(1.0);
  auto set = make_set(1, t0, {
    make_m(1, t0, Vec3d(1, 0, 0), quat_identity(), 0.5),
    make_m(1, t0, Vec3d(1.5, 0, 0),
      quat_from_axis_angle(Vec3d(0, 1, 0), 1.0), 0.2),
  });
  ObservationProcessResult res;
  ASSERT_EQ(
    mgr.process_observation(set, res), ObservationProcessStatus::Initialized);
  EXPECT_TRUE(res.track_created);
  EXPECT_EQ(res.selected_candidate_index, 1);  // lower RMSE
  EXPECT_NEAR(cv::norm(mgr.track(id_of(1))->ekf.state().p - Vec3d(1.5, 0, 0)),
    0.0, 1e-9);
}

TEST(VmtCandidateSelection, B_AmbiguityDiagnostics)
{
  CandidateSelector sel;
  const Timestamp t0 = seconds_to_timestamp(2.0);
  // Similar poses
  auto set_close = make_set(1, t0, {
    make_m(1, t0, Vec3d(1, 0, 0), quat_identity(), 0.10),
    make_m(1, t0, Vec3d(1.01, 0, 0), quat_identity(), 0.12),
  });
  std::vector<RankedCandidate> ranked;
  auto d1 = sel.characterize(set_close, ranked);
  EXPECT_EQ(d1.usable_count, 2);
  EXPECT_FALSE(d1.materially_ambiguous);

  // Different poses, similar RMSE
  auto set_far = make_set(1, t0, {
    make_m(1, t0, Vec3d(1, 0, 0), quat_identity(), 0.20),
    make_m(1, t0, Vec3d(2, 0, 0),
      quat_from_axis_angle(Vec3d(0, 0, 1), 90.0 * CV_PI / 180.0), 0.25),
  });
  auto d2 = sel.characterize(set_far, ranked);
  EXPECT_TRUE(d2.materially_ambiguous);
  EXPECT_GT(d2.max_orientation_separation_deg, 80.0);
  EXPECT_GT(d2.max_position_separation_m, 0.5);

  std::ofstream f(evidence_path("ambiguity_characterization.csv"));
  f << "case,usable,rmse_spread,pos_sep,orient_deg,material\n";
  f << "close," << d1.usable_count << "," << d1.rmse_spread << ","
    << d1.max_position_separation_m << "," << d1.max_orientation_separation_deg
    << "," << d1.materially_ambiguous << "\n";
  f << "far," << d2.usable_count << "," << d2.rmse_spread << ","
    << d2.max_position_separation_m << "," << d2.max_orientation_separation_deg
    << "," << d2.materially_ambiguous << "\n";
}

TEST(VmtCandidateSelection, C_EvaluateAgainstSamePredictedState)
{
  TrackManagerConfig cfg;
  cfg.candidate_selection.enable_nis_gate = false;
  MarkerTrackManager mgr(cfg);
  const Timestamp t0 = seconds_to_timestamp(3.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_m(1, t0, Vec3d(0, 0, 1), quat_identity(), 0.1)),
    TrackManagerStatus::Ok);

  auto set = make_set(1, t0, {
    make_m(1, t0, Vec3d(0.05, 0, 1), quat_identity(), 0.2),
    make_m(1, t0, Vec3d(0.1, 0, 1), quat_identity(), 0.3),
  });
  // Duplicate stamp protection blocks process; evaluate manually.
  std::vector<RankedCandidate> ranked;
  mgr.selector().characterize(set, ranked);
  ASSERT_TRUE(mgr.selector().evaluate_against_track(
    mgr.track(id_of(1))->ekf, set, ranked));
  int n_eval = 0;
  for (const auto & rc : ranked) {
    if (rc.evaluated) {
      ++n_eval;
      EXPECT_EQ(rc.evaluation.status, EkfMeasureStatus::Ok);
    }
  }
  EXPECT_EQ(n_eval, 2);
  // State unchanged.
  EXPECT_NEAR(cv::norm(mgr.track(id_of(1))->ekf.state().p - Vec3d(0, 0, 1)),
    0.0, 1e-12);
}

TEST(VmtCandidateSelection, D_ReprojectionRanking)
{
  CandidateSelector sel;
  const Timestamp t0 = seconds_to_timestamp(4.0);
  auto set = make_set(1, t0, {
    make_m(1, t0, Vec3d(0, 0, 1), quat_identity(), 0.8),
    make_m(1, t0, Vec3d(0, 0, 1.1), quat_identity(), 0.1),
  });
  std::vector<RankedCandidate> ranked;
  sel.characterize(set, ranked);
  for (auto & rc : ranked) {
    if (rc.usable) {
      rc.ranking_score =
        set.candidates[static_cast<std::size_t>(rc.set_index)]
          .measurement.reprojection_rmse;
    }
  }
  EXPECT_EQ(
    sel.select_best(ranked, CandidateRankingMode::ReprojectionRmse, false), 1);
}

TEST(VmtCandidateSelection, E_MinimumNisRanking)
{
  TrackManagerConfig cfg;
  cfg.candidate_selection.enable_nis_gate = false;
  cfg.candidate_selection.ranking_mode = CandidateRankingMode::MinimumNis;
  MarkerTrackManager mgr(cfg);
  const Timestamp t0 = seconds_to_timestamp(5.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_m(1, t0, Vec3d(0, 0, 1), quat_identity(), 0.1)),
    TrackManagerStatus::Ok);

  const Timestamp t1 = seconds_to_timestamp(5.1);
  ASSERT_EQ(mgr.predict(id_of(1), t1), TrackManagerStatus::Ok);
  // Near measurement vs far (higher NIS).
  auto set = make_set(1, t1, {
    make_m(1, t1, Vec3d(2, 0, 1), quat_identity(), 0.05, 0.01, 0.01),
    make_m(1, t1, Vec3d(0.02, 0, 1), quat_identity(), 0.50, 0.01, 0.01),
  });
  ObservationProcessResult res;
  ASSERT_EQ(mgr.process_observation(set, res), ObservationProcessStatus::Applied);
  EXPECT_EQ(res.selected_candidate_index, 1);
}

TEST(VmtCandidateSelection, F_LikelihoodVsMinNis)
{
  // High-uncertainty candidate can have lower NIS but worse likelihood.
  CandidateSelector sel;
  DirectPoseEkf ekf;
  const Timestamp t0 = seconds_to_timestamp(6.0);
  const Quatd q = quat_identity();
  ASSERT_EQ(
    ekf.initialize(t0, Vec3d(0, 0, 1), q, make_P(q, 0.001, 0.001)),
    EkfInitStatus::Ok);

  auto set = make_set(1, t0, {
    // Far but huge R → small NIS
    make_m(1, t0, Vec3d(0.5, 0, 1), q, 0.1, 10.0, 10.0),
    // Close with tight R
    make_m(1, t0, Vec3d(0.01, 0, 1), q, 0.2, 0.001, 0.001),
  });
  std::vector<RankedCandidate> ranked;
  sel.characterize(set, ranked);
  ASSERT_TRUE(sel.evaluate_against_track(ekf, set, ranked));
  for (auto & rc : ranked) {
    if (rc.usable) {
      rc.ranking_score =
        set.candidates[static_cast<std::size_t>(rc.set_index)]
          .measurement.reprojection_rmse;
    }
  }
  const int nis_best =
    sel.select_best(ranked, CandidateRankingMode::MinimumNis, false);
  const int like_best =
    sel.select_best(ranked, CandidateRankingMode::InnovationLikelihood, false);
  EXPECT_EQ(nis_best, 0);
  EXPECT_EQ(like_best, 1);

  std::ofstream f(evidence_path("ranking_nis_vs_likelihood.csv"));
  f << "cand,nis,logdet,like_score,rmse\n";
  for (const auto & rc : ranked) {
    if (!rc.usable) {
      continue;
    }
    f << rc.candidate_index << "," << rc.evaluation.nis << ","
      << rc.log_det_S << "," << (rc.evaluation.nis + rc.log_det_S) << ","
      << rc.ranking_score << "\n";
  }
}

TEST(VmtCandidateSelection, G_LogDeterminant)
{
  cv::Matx66d S = cv::Matx66d::eye();
  for (int i = 0; i < 6; ++i) {
    S(i, i) = 0.25 * (i + 1);
  }
  double logdet = 0;
  ASSERT_TRUE(CandidateSelector::log_determinant_spd(S, logdet));
  double ref = 0;
  for (int i = 0; i < 6; ++i) {
    ref += std::log(0.25 * (i + 1));
  }
  EXPECT_NEAR(logdet, ref, 1e-12);

  S(0, 0) = -1.0;
  EXPECT_FALSE(CandidateSelector::log_determinant_spd(S, logdet));
}

TEST(VmtCandidateSelection, H_NisGating)
{
  TrackManagerConfig cfg;
  cfg.candidate_selection.enable_nis_gate = true;
  cfg.candidate_selection.nis_threshold = kChi2_6_p99;
  cfg.candidate_selection.ranking_mode = CandidateRankingMode::MinimumNis;
  MarkerTrackManager mgr(cfg);
  const Timestamp t0 = seconds_to_timestamp(7.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_m(1, t0, Vec3d(0, 0, 1), quat_identity(), 0.1,
      0.001, 0.001)),
    TrackManagerStatus::Ok);
  const Timestamp t1 = seconds_to_timestamp(7.1);
  ASSERT_EQ(mgr.predict(id_of(1), t1), TrackManagerStatus::Ok);

  auto set = make_set(1, t1, {
    make_m(1, t1, Vec3d(5, 0, 1), quat_identity(), 0.1, 0.001, 0.001),
  });
  ObservationProcessResult res;
  EXPECT_EQ(
    mgr.process_observation(set, res),
    ObservationProcessStatus::AllCandidatesRejected);
  EXPECT_TRUE(res.observation_rejected);
  EXPECT_FALSE(res.measurement_applied);
}

TEST(VmtCandidateSelection, I_RejectAllNoCorrection)
{
  TrackManagerConfig cfg;
  cfg.candidate_selection.enable_nis_gate = true;
  cfg.candidate_selection.nis_threshold = 0.01;  // very tight
  MarkerTrackManager mgr(cfg);
  const Timestamp t0 = seconds_to_timestamp(8.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_m(1, t0, Vec3d(0, 0, 1), quat_identity(), 0.1)),
    TrackManagerStatus::Ok);
  const DirectPoseState before = mgr.track(id_of(1))->ekf.state();
  const Timestamp t1 = seconds_to_timestamp(8.1);
  ASSERT_EQ(mgr.predict(id_of(1), t1), TrackManagerStatus::Ok);
  auto set = make_set(1, t1, {
    make_m(1, t1, Vec3d(0.2, 0, 1), quat_identity(), 0.1),
    make_m(1, t1, Vec3d(0.3, 0, 1), quat_identity(), 0.2),
  });
  ObservationProcessResult res;
  mgr.process_observation(set, res);
  EXPECT_FALSE(res.measurement_applied);
  EXPECT_NEAR(cv::norm(mgr.track(id_of(1))->ekf.state().p - before.p), 0.0, 1e-12);
}

TEST(VmtCandidateSelection, J_ExactlyOneCorrectionPerObservation)
{
  TrackManagerConfig cfg;
  cfg.candidate_selection.enable_nis_gate = false;
  MarkerTrackManager mgr(cfg);
  const Timestamp t0 = seconds_to_timestamp(9.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_m(1, t0, Vec3d(0, 0, 1), quat_identity(), 0.1)),
    TrackManagerStatus::Ok);
  const Timestamp t1 = seconds_to_timestamp(9.1);
  ASSERT_EQ(mgr.predict(id_of(1), t1), TrackManagerStatus::Ok);
  auto set = make_set(1, t1, {
    make_m(1, t1, Vec3d(0.05, 0, 1), quat_identity(), 0.3),
    make_m(1, t1, Vec3d(0.04, 0, 1), quat_identity(), 0.1),
  });
  ObservationProcessResult res;
  ASSERT_EQ(mgr.process_observation(set, res), ObservationProcessStatus::Applied);
  EXPECT_EQ(mgr.track(id_of(1))->accepted_observation_count, 2);
  // Second process same stamp → duplicate
  ObservationProcessResult res2;
  EXPECT_EQ(
    mgr.process_observation(set, res2),
    ObservationProcessStatus::DuplicateObservation);
  EXPECT_EQ(mgr.track(id_of(1))->accepted_observation_count, 2);
}

TEST(VmtCandidateSelection, K_DuplicateProtectionInit)
{
  MarkerTrackManager mgr;
  const Timestamp t0 = seconds_to_timestamp(10.0);
  auto set = make_set(1, t0, {
    make_m(1, t0, Vec3d(0, 0, 1), quat_identity(), 0.1),
  });
  ObservationProcessResult res;
  ASSERT_EQ(
    mgr.process_observation(set, res), ObservationProcessStatus::Initialized);
  ObservationProcessResult res2;
  EXPECT_EQ(
    mgr.process_observation(set, res2),
    ObservationProcessStatus::DuplicateObservation);
}

TEST(VmtCandidateSelection, L_TentativeConfirmation)
{
  TrackManagerConfig cfg;
  cfg.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.confirmation_accepted_count = 2;
  cfg.candidate_selection.confirmation_accepted_count = 2;
  cfg.candidate_selection.require_disambiguation_if_init_ambiguous = true;
  cfg.candidate_selection.enable_nis_gate = false;
  MarkerTrackManager mgr(cfg);

  const Timestamp t0 = seconds_to_timestamp(0.0);
  // Ambiguous init
  auto set0 = make_set(1, t0, {
    make_m(1, t0, Vec3d(1, 0, 0), quat_identity(), 0.20),
    make_m(1, t0, Vec3d(2, 0, 0),
      quat_from_axis_angle(Vec3d(0, 0, 1), 1.5), 0.25),
  });
  ObservationProcessResult r0;
  ASSERT_EQ(mgr.process_observation(set0, r0), ObservationProcessStatus::Initialized);
  EXPECT_TRUE(mgr.track(id_of(1))->init_was_ambiguous);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Tentative);

  // Second accept: single candidate — not disambiguating after ambiguous init.
  const Timestamp t1 = seconds_to_timestamp(0.1);
  ASSERT_EQ(mgr.predict(id_of(1), t1), TrackManagerStatus::Ok);
  auto set1 = make_set(1, t1, {
    make_m(1, t1, mgr.track(id_of(1))->ekf.state().p,
      mgr.track(id_of(1))->ekf.state().q, 0.1),
  });
  ObservationProcessResult r1;
  ASSERT_EQ(mgr.process_observation(set1, r1), ObservationProcessStatus::Applied);
  EXPECT_FALSE(mgr.track(id_of(1))->has_disambiguating_accept);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Tentative);

  // Still-materially-ambiguous accept must NOT confirm.
  const Timestamp t2 = seconds_to_timestamp(0.2);
  ASSERT_EQ(mgr.predict(id_of(1), t2), TrackManagerStatus::Ok);
  auto set2 = make_set(1, t2, {
    make_m(1, t2, mgr.track(id_of(1))->ekf.state().p,
      mgr.track(id_of(1))->ekf.state().q, 0.15),
    make_m(1, t2, Vec3d(5, 0, 0),
      quat_from_axis_angle(Vec3d(0, 0, 1), 2.0), 0.20),
  });
  ObservationProcessResult r2;
  ASSERT_EQ(mgr.process_observation(set2, r2), ObservationProcessStatus::Applied);
  EXPECT_TRUE(r2.ambiguity.materially_ambiguous);
  EXPECT_FALSE(mgr.track(id_of(1))->has_disambiguating_accept);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Tentative);

  // Distinguishable alternatives (pose-far + large RMSE spread) → confirm.
  const Timestamp t3 = seconds_to_timestamp(0.3);
  ASSERT_EQ(mgr.predict(id_of(1), t3), TrackManagerStatus::Ok);
  auto set3 = make_set(1, t3, {
    make_m(1, t3, mgr.track(id_of(1))->ekf.state().p,
      mgr.track(id_of(1))->ekf.state().q, 0.05),
    make_m(1, t3, Vec3d(5, 0, 0),
      quat_from_axis_angle(Vec3d(0, 0, 1), 2.0), 2.5),
  });
  ObservationProcessResult r3;
  ASSERT_EQ(mgr.process_observation(set3, r3), ObservationProcessStatus::Applied);
  EXPECT_FALSE(r3.ambiguity.materially_ambiguous);
  EXPECT_TRUE(mgr.track(id_of(1))->has_disambiguating_accept);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Confirmed);
}

TEST(VmtCandidateSelection, M_TentativeRecovery)
{
  TrackManagerConfig cfg;
  cfg.candidate_selection.enable_nis_gate = true;
  cfg.candidate_selection.nis_threshold = 1.0;  // tight → gate rejects
  cfg.candidate_selection.enable_tentative_recovery = true;
  cfg.candidate_selection.min_observation_rejects_before_recovery = 2;
  cfg.candidate_selection.recovery_orientation_deg = 20.0;
  cfg.candidate_selection.ranking_mode = CandidateRankingMode::MinimumNis;
  cfg.candidate_selection.require_disambiguation_if_init_ambiguous = true;
  cfg.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.confirmation_accepted_count = 5;
  cfg.candidate_selection.confirmation_accepted_count = 5;
  MarkerTrackManager mgr(cfg);

  const Timestamp t0 = seconds_to_timestamp(0.0);
  // Init on "wrong" branch (lowest RMSE). Subsequent observations omit that
  // self-consistent branch so the gate rejects everything and recovery can
  // reinitialize to the materially different lowest-RMSE hypothesis.
  const Quatd q_wrong = quat_from_axis_angle(Vec3d(0, 0, 1), 1.5);
  const Quatd q_right = quat_identity();
  auto set0 = make_set(1, t0, {
    make_m(1, t0, Vec3d(0, 0, 1), q_wrong, 0.05),
    make_m(1, t0, Vec3d(0, 0, 1), q_right, 0.06),
  });
  ObservationProcessResult r0;
  ASSERT_EQ(mgr.process_observation(set0, r0), ObservationProcessStatus::Initialized);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Tentative);

  for (int k = 1; k <= 3; ++k) {
    const Timestamp tk = seconds_to_timestamp(0.1 * k);
    ASSERT_EQ(mgr.predict(id_of(1), tk), TrackManagerStatus::Ok);
    auto set = make_set(1, tk, {
      make_m(1, tk, Vec3d(0, 0, 1), q_right, 0.05, 0.001, 0.001),
      make_m(1, tk, Vec3d(3, 0, 1),
        quat_from_axis_angle(Vec3d(0, 1, 0), 1.0), 0.40, 0.001, 0.001),
    });
    ObservationProcessResult res;
    mgr.process_observation(set, res);
    if (res.status == ObservationProcessStatus::RecoveredAndApplied) {
      EXPECT_GT(mgr.track(id_of(1))->recovery_count, 0);
      EXPECT_LT(quat_angle_deg(mgr.track(id_of(1))->ekf.state().q, q_right), 5.0);
      return;
    }
  }
  EXPECT_GT(mgr.track(id_of(1))->recovery_count, 0);
}

TEST(VmtCandidateSelection, N_ConfirmedProtectedFromAutoJump)
{
  TrackManagerConfig cfg;
  cfg.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.confirmation_accepted_count = 1;
  cfg.candidate_selection.confirmation_accepted_count = 1;
  cfg.candidate_selection.require_disambiguation_if_init_ambiguous = false;
  cfg.candidate_selection.enable_tentative_recovery = true;
  cfg.candidate_selection.enable_nis_gate = true;
  cfg.candidate_selection.nis_threshold = 0.5;
  MarkerTrackManager mgr(cfg);
  const Timestamp t0 = seconds_to_timestamp(0.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_m(1, t0, Vec3d(0, 0, 1), quat_identity(), 0.1)),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Confirmed);

  for (int k = 1; k <= 3; ++k) {
    const Timestamp tk = seconds_to_timestamp(0.1 * k);
    ASSERT_EQ(mgr.predict(id_of(1), tk), TrackManagerStatus::Ok);
    auto set = make_set(1, tk, {
      make_m(1, tk, Vec3d(0, 0, 1),
        quat_from_axis_angle(Vec3d(0, 0, 1), 2.0), 0.05),
    });
    ObservationProcessResult res;
    mgr.process_observation(set, res);
    EXPECT_NE(res.status, ObservationProcessStatus::RecoveredAndApplied);
  }
  EXPECT_EQ(mgr.track(id_of(1))->recovery_count, 0);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Confirmed);
}

TEST(VmtCandidateSelection, O_MultipleIndependentTracks)
{
  TrackManagerConfig cfg;
  cfg.candidate_selection.enable_nis_gate = false;
  MarkerTrackManager mgr(cfg);
  const Timestamp t0 = seconds_to_timestamp(0.0);
  ObservationProcessResult r;
  ASSERT_EQ(
    mgr.process_observation(
      make_set(1, t0, {make_m(1, t0, Vec3d(1, 0, 0), quat_identity(), 0.1)}), r),
    ObservationProcessStatus::Initialized);
  ASSERT_EQ(
    mgr.process_observation(
      make_set(2, t0, {make_m(2, t0, Vec3d(0, 2, 0), quat_identity(), 0.1)}), r),
    ObservationProcessStatus::Initialized);
  const Timestamp t1 = seconds_to_timestamp(0.1);
  mgr.predict_all(t1);
  ASSERT_EQ(
    mgr.process_observation(
      make_set(1, t1, {make_m(1, t1, Vec3d(1.05, 0, 0), quat_identity(), 0.1)}),
      r),
    ObservationProcessStatus::Applied);
  EXPECT_NEAR(cv::norm(mgr.track(id_of(2))->ekf.state().p - Vec3d(0, 2, 0)),
    0.0, 1e-9);
}

// Synthetic ranking comparison using geometric pipeline (GT for metrics only).
TEST(VmtCandidateSelection, SyntheticRankingComparison)
{
  CameraCalibration calib;
  calib.K = cv::Matx33d(800, 0, 320, 0, 800, 240, 0, 0, 1);
  calib.distortion_model = DistortionModel::None;
  calib.image_width = 640;
  calib.image_height = 480;
  const double side = 1.0;

  CameraExtrinsics ext;
  {
    const cv::Matx33d R_opt(0, 0, 1, -1, 0, 0, 0, -1, 0);
    cv::Mat rvec;
    cv::Rodrigues(cv::Mat(R_opt), rvec);
    ASSERT_TRUE(rodrigues_to_quat(
      Vec3d(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2)),
      ext.q_BC));
  }
  ext.p_BC = Vec3d(0.1, 0, 0.05);

  const Vec3d p_gt(0, 0, 0);
  const Quatd q_gt = quat_from_axis_angle(Vec3d(0, 1, 0), 90.0 * CV_PI / 180.0);

  auto build_set = [&](
                     Timestamp stamp, const Vec3d & p_MB, const Quatd & q_MB,
                     double noise_px, PoseCandidateSet & out,
                     int & gt_branch) {
    CameraPoseQuery query;
    query.set_extrinsics(ext);
    query.navigation().positions().clear();
    query.navigation().attitudes().clear();
    ASSERT_EQ(
      query.navigation().insert_position({stamp, p_MB}), NavInsertStatus::Ok);
    ASSERT_EQ(
      query.navigation().insert_attitude({stamp, q_MB}), NavInsertStatus::Ok);
    CameraPose cam;
    ASSERT_EQ(query.query(stamp, cam), NavQueryStatus::Ok);

    cv::Matx33d R_MC, R_MA;
    ASSERT_TRUE(quat_to_rotation_matrix(cam.q_MC, R_MC));
    ASSERT_TRUE(quat_to_rotation_matrix(q_gt, R_MA));
    const cv::Matx33d R_CA = R_MC.t() * R_MA;
    const Vec3d t_CA = R_MC.t() * (p_gt - cam.p_MC);
    cv::Mat rvec_mat;
    cv::Rodrigues(cv::Mat(R_CA), rvec_mat);
    Vec3d r_CA(
      rvec_mat.at<double>(0), rvec_mat.at<double>(1), rvec_mat.at<double>(2));

    const auto obj = square_marker_object_points_vec(side);
    std::vector<cv::Point2d> img;
    cv::projectPoints(
      obj, r_CA, t_CA, cv::Mat(calib.K), distortion_coeffs_mat(calib), img);
    std::mt19937 rng(static_cast<unsigned>(stamp % 100000));
    std::normal_distribution<double> N(0.0, noise_px);
    MarkerObservation obs;
    obs.id = 42;
    for (int i = 0; i < 4; ++i) {
      obs.corners[static_cast<std::size_t>(i)] = cv::Point2f(
        static_cast<float>(img[static_cast<std::size_t>(i)].x + N(rng)),
        static_cast<float>(img[static_cast<std::size_t>(i)].y + N(rng)));
    }

    MarkerPoseResult pose;
    ASSERT_EQ(
      SquareMarkerPnp().localize(obs, calib, side, pose), LocalizeStatus::Ok);
    ImageNoiseModel noise;
    noise.sigma_u_px = 0.5;
    PnpCovarianceEstimator cov_est;
    MapPoseTransformer xform;

    out = PoseCandidateSet{};
    out.identity = id_of(42);
    out.stamp = stamp;
    gt_branch = -1;
    double best = 1e300;
    for (std::size_t i = 0; i < pose.candidates.size(); ++i) {
      const auto & c = pose.candidates[i];
      if (!c.geometrically_valid) {
        continue;
      }
      PnpCovarianceResult cov;
      cov_est.estimate(c, calib, side, noise, cov);
      MapMarkerMeasurement m;
      ASSERT_EQ(
        xform.transform(42, stamp, c, cam, &cov, m), MapTransformStatus::Ok);
      PoseCandidateItem item;
      item.candidate_index = static_cast<int>(i);
      item.measurement = m;
      out.candidates.push_back(item);
      if (m.pose_valid) {
        const double s =
          cv::norm(m.p_MA - p_gt) + 0.01 * quat_angle_deg(m.q_MA, q_gt);
        if (s < best) {
          best = s;
          gt_branch = item.candidate_index;
        }
      }
    }
  };

  struct ModeStats
  {
    int correct = 0;
    int incorrect = 0;
    int accepted = 0;
    int rejected = 0;
    int recovered = 0;
    double pos_err_sum = 0;
    double rot_err_sum = 0;
    int err_n = 0;
  };

  auto run_mode = [&](CandidateRankingMode mode, ModeStats & st) {
    TrackManagerConfig cfg;
    cfg.candidate_selection.ranking_mode = mode;
    cfg.candidate_selection.enable_nis_gate = true;
    cfg.candidate_selection.nis_threshold = kChi2_6_p99;
    cfg.candidate_selection.enable_tentative_recovery = true;
    cfg.candidate_selection.min_observation_rejects_before_recovery = 2;
    cfg.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
    cfg.confirmation_accepted_count = 3;
    cfg.candidate_selection.confirmation_accepted_count = 3;
    MarkerTrackManager mgr(cfg);

    const std::vector<std::pair<Vec3d, Quatd>> views = {
      {Vec3d(-8, 0, 2), quat_identity()},
      {Vec3d(-12, 1, 2.5), quat_from_axis_angle(Vec3d(0, 0, 1), 0.1)},
      {Vec3d(-18, -1, 3), quat_from_axis_angle(Vec3d(0, 0, 1), -0.15)},
      {Vec3d(-25, 0.5, 4), quat_identity()},
      {Vec3d(-35, 0, 5), quat_from_axis_angle(Vec3d(0, 0, 1), 0.05)},
      {Vec3d(-40, -0.5, 5.5), quat_identity()},
    };

    for (std::size_t vi = 0; vi < views.size(); ++vi) {
      const Timestamp tk = seconds_to_timestamp(0.5 * static_cast<double>(vi));
      if (mgr.has_track(id_of(42))) {
        mgr.predict(id_of(42), tk);
      }
      PoseCandidateSet set;
      int gt_branch = -1;
      build_set(tk, views[vi].first, views[vi].second, 0.3, set, gt_branch);
      if (set.candidates.empty()) {
        continue;
      }
      ObservationProcessResult res;
      mgr.process_observation(set, res);
      if (res.observation_accepted) {
        ++st.accepted;
        if (res.selected_candidate_index == gt_branch) {
          ++st.correct;
        } else if (res.selected_candidate_index >= 0) {
          // Near-equivalent poses: only count incorrect if materially different.
          const auto & msel =
            set.candidates[static_cast<std::size_t>(res.selected_set_index)]
              .measurement;
          if (cv::norm(msel.p_MA - p_gt) > 0.5 ||
            quat_angle_deg(msel.q_MA, q_gt) > 20.0)
          {
            ++st.incorrect;
          } else {
            ++st.correct;
          }
        }
      }
      if (res.observation_rejected) {
        ++st.rejected;
      }
      if (res.recovered) {
        ++st.recovered;
      }
      if (mgr.has_track(id_of(42))) {
        st.pos_err_sum += cv::norm(mgr.track(id_of(42))->ekf.state().p - p_gt);
        st.rot_err_sum +=
          quat_angle_deg(mgr.track(id_of(42))->ekf.state().q, q_gt);
        ++st.err_n;
      }
    }
  };

  ModeStats s_rmse, s_nis, s_like;
  run_mode(CandidateRankingMode::ReprojectionRmse, s_rmse);
  run_mode(CandidateRankingMode::MinimumNis, s_nis);
  run_mode(CandidateRankingMode::InnovationLikelihood, s_like);

  std::ofstream f(evidence_path("ranking_mode_comparison.csv"));
  f << "mode,correct,incorrect,accepted,rejected,recovered,mean_pos_err,"
       "mean_rot_err_deg\n";
  auto dump = [&](const char * name, const ModeStats & s) {
    const double pe = s.err_n ? s.pos_err_sum / s.err_n : 0;
    const double re = s.err_n ? s.rot_err_sum / s.err_n : 0;
    f << name << "," << s.correct << "," << s.incorrect << "," << s.accepted
      << "," << s.rejected << "," << s.recovered << "," << pe << "," << re
      << "\n";
  };
  dump("rmse", s_rmse);
  dump("min_nis", s_nis);
  dump("likelihood", s_like);

  // All modes should make progress on this sequence.
  EXPECT_GT(s_like.accepted + s_nis.accepted + s_rmse.accepted, 0);
}
