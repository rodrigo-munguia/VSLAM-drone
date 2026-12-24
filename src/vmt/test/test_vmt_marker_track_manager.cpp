// Multi-marker filter bank and basic track lifecycle (VMT-IMPL-A6a).

#include "direct_pose_ekf.hpp"
#include "marker_identity.hpp"
#include "marker_track_manager.hpp"
#include "quat_math.hpp"

#include <opencv2/aruco.hpp>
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

cv::Matx<double, 7, 7> make_P(const Quatd & q, double pos_var = 0.01)
{
  cv::Matx<double, 7, 7> A = cv::Matx<double, 7, 7>::zeros();
  for (int i = 0; i < 3; ++i) {
    A(i, i) = std::sqrt(pos_var);
  }
  for (int i = 3; i < 7; ++i) {
    A(i, i) = std::sqrt(pos_var * 0.1);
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

MapMarkerMeasurement make_meas(
  int marker_id,
  Timestamp stamp,
  const Vec3d & p,
  const Quatd & q,
  double rmse = 0.1)
{
  MapMarkerMeasurement m;
  m.marker_id = marker_id;
  m.stamp = stamp;
  m.p_MA = p;
  EXPECT_TRUE(quat_normalize(q, m.q_MA));
  m.pose_valid = true;
  m.covariance_valid = true;
  m.covariance = make_P(m.q_MA);
  m.reprojection_rmse = rmse;
  m.projected_size_px = 40.0;
  m.status = MapTransformStatus::Ok;
  return m;
}

MarkerIdentity id_of(int marker_id, int dict = kDict)
{
  return MarkerIdentity{dict, marker_id};
}

}  // namespace

// ---------------------------------------------------------------------------
// A. Independent track creation
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, A_IndependentTrackCreation)
{
  MarkerTrackManager mgr;
  const Timestamp t0 = seconds_to_timestamp(1.0);
  ASSERT_EQ(
    mgr.create_track(
      id_of(1), make_meas(1, t0, Vec3d(1, 0, 0), quat_identity())),
    TrackManagerStatus::Ok);
  ASSERT_EQ(
    mgr.create_track(
      id_of(2),
      make_meas(
        2, t0, Vec3d(0, 2, 0),
        quat_from_axis_angle(Vec3d(0, 0, 1), 0.3))),
    TrackManagerStatus::Ok);
  ASSERT_EQ(
    mgr.create_track(
      id_of(3), make_meas(3, t0, Vec3d(0, 0, 3), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.size(), 3u);

  const MarkerTrack * t1 = mgr.track(id_of(1));
  const MarkerTrack * t2 = mgr.track(id_of(2));
  ASSERT_NE(t1, nullptr);
  ASSERT_NE(t2, nullptr);
  EXPECT_NEAR(cv::norm(t1->ekf.state().p - Vec3d(1, 0, 0)), 0.0, 1e-12);
  EXPECT_NEAR(cv::norm(t2->ekf.state().p - Vec3d(0, 2, 0)), 0.0, 1e-12);
  EXPECT_NE(t1->ekf.state().P(0, 0), 0.0);
}

// ---------------------------------------------------------------------------
// B. Identity association
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, B_IdentityAssociation)
{
  MarkerTrackManager mgr;
  const Timestamp t0 = seconds_to_timestamp(2.0);
  ASSERT_EQ(
    mgr.create_track(id_of(5), make_meas(5, t0, Vec3d(1, 1, 1), quat_identity())),
    TrackManagerStatus::Ok);

  // Same marker_id, different dictionary → separate track.
  ASSERT_EQ(
    mgr.create_track(
      id_of(5, kDict + 1),
      make_meas(5, t0, Vec3d(9, 9, 9), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.size(), 2u);

  // Wrong marker_id on apply → identity mismatch.
  EXPECT_EQ(
    mgr.apply_measurement(
      id_of(5), make_meas(7, t0, Vec3d(1.1, 1, 1), quat_identity())),
    TrackManagerStatus::IdentityMismatch);

  // Cannot update dict-A track with identity of dict-B.
  const auto * ta = mgr.track(id_of(5));
  const auto * tb = mgr.track(id_of(5, kDict + 1));
  ASSERT_NE(ta, nullptr);
  ASSERT_NE(tb, nullptr);
  EXPECT_NEAR(cv::norm(ta->ekf.state().p - Vec3d(1, 1, 1)), 0.0, 1e-9);
  EXPECT_NEAR(cv::norm(tb->ekf.state().p - Vec3d(9, 9, 9)), 0.0, 1e-9);
}

// ---------------------------------------------------------------------------
// C. Independent measurement correction
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, C_IndependentMeasurementCorrection)
{
  MarkerTrackManager mgr;
  const Timestamp t0 = seconds_to_timestamp(3.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_meas(1, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  ASSERT_EQ(
    mgr.create_track(id_of(2), make_meas(2, t0, Vec3d(5, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);

  const Timestamp t1 = seconds_to_timestamp(3.1);
  ASSERT_EQ(
    mgr.apply_measurement(
      id_of(1), make_meas(1, t1, Vec3d(0.2, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);

  EXPECT_NEAR(
    cv::norm(mgr.track(id_of(2))->ekf.state().p - Vec3d(5, 0, 1)), 0.0, 1e-12);
  EXPECT_EQ(mgr.track(id_of(2))->ekf.state().stamp, t0);
  EXPECT_EQ(mgr.track(id_of(1))->ekf.state().stamp, t1);
  EXPECT_NE(cv::norm(mgr.track(id_of(1))->ekf.state().p - Vec3d(0, 0, 1)), 0.0);
}

// ---------------------------------------------------------------------------
// D. Track prediction
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, D_TrackPrediction)
{
  TrackManagerConfig cfg;
  cfg.process_noise.s_p = kProvisionalSp_m2_per_s;
  cfg.process_noise.s_theta = kProvisionalStheta_rad2_per_s;
  MarkerTrackManager mgr(cfg);
  const Timestamp t0 = seconds_to_timestamp(0.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_meas(1, t0, Vec3d(0, 0, 0), quat_identity())),
    TrackManagerStatus::Ok);
  ASSERT_EQ(
    mgr.create_track(id_of(2), make_meas(2, t0, Vec3d(1, 0, 0), quat_identity())),
    TrackManagerStatus::Ok);

  const double p00 = mgr.track(id_of(1))->ekf.state().P(0, 0);
  ASSERT_EQ(mgr.predict(id_of(1), seconds_to_timestamp(1.0)), TrackManagerStatus::Ok);
  ASSERT_EQ(mgr.predict(id_of(2), seconds_to_timestamp(2.0)), TrackManagerStatus::Ok);

  EXPECT_EQ(mgr.track(id_of(1))->ekf.state().stamp, seconds_to_timestamp(1.0));
  EXPECT_EQ(mgr.track(id_of(2))->ekf.state().stamp, seconds_to_timestamp(2.0));
  EXPECT_GT(mgr.track(id_of(1))->ekf.state().P(0, 0), p00);
  // Observation history unchanged by prediction.
  EXPECT_EQ(mgr.track(id_of(1))->accepted_observation_count, 1);
  EXPECT_EQ(mgr.track(id_of(1))->last_accepted_stamp, t0);

  // Backward predict fails without rewind.
  EXPECT_EQ(
    mgr.predict(id_of(1), seconds_to_timestamp(0.5)),
    TrackManagerStatus::PredictFailed);
  EXPECT_EQ(mgr.track(id_of(1))->ekf.state().stamp, seconds_to_timestamp(1.0));
}

// ---------------------------------------------------------------------------
// E. Observation history
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, E_ObservationHistory)
{
  MarkerTrackManager mgr;
  const Timestamp t0 = seconds_to_timestamp(10.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_meas(1, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  const MarkerTrack * t = mgr.track(id_of(1));
  EXPECT_EQ(t->first_accepted_stamp, t0);
  EXPECT_EQ(t->last_accepted_stamp, t0);
  EXPECT_EQ(t->last_decoded_stamp, t0);
  EXPECT_EQ(t->accepted_observation_count, 1);

  ASSERT_EQ(
    mgr.note_decoded_observation(id_of(1), seconds_to_timestamp(10.5)),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(1))->last_decoded_stamp, seconds_to_timestamp(10.5));
  EXPECT_EQ(mgr.track(id_of(1))->last_accepted_stamp, t0);

  ASSERT_EQ(mgr.predict(id_of(1), seconds_to_timestamp(11.0)), TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(1))->accepted_observation_count, 1);
  EXPECT_EQ(mgr.track(id_of(1))->last_accepted_stamp, t0);

  ASSERT_EQ(
    mgr.apply_measurement(
      id_of(1),
      make_meas(1, seconds_to_timestamp(11.0), Vec3d(0.05, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(1))->accepted_observation_count, 2);
  EXPECT_EQ(mgr.track(id_of(1))->last_accepted_stamp, seconds_to_timestamp(11.0));
}

// ---------------------------------------------------------------------------
// F. Tentative / confirmed lifecycle
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, F_TentativeConfirmedLifecycle)
{
  TrackManagerConfig cfg;
  cfg.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.confirmation_accepted_count = 3;
  MarkerTrackManager mgr(cfg);
  const Timestamp t0 = seconds_to_timestamp(0.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_meas(1, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Tentative);

  ASSERT_EQ(
    mgr.apply_measurement(
      id_of(1), make_meas(1, seconds_to_timestamp(0.1), Vec3d(0.01, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Tentative);

  ASSERT_EQ(
    mgr.apply_measurement(
      id_of(1), make_meas(1, seconds_to_timestamp(0.2), Vec3d(0.02, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Confirmed);
  EXPECT_EQ(mgr.track(id_of(1))->accepted_observation_count, 3);

  // Unobserved gap: remains Confirmed.
  ASSERT_EQ(
    mgr.predict(id_of(1), seconds_to_timestamp(5.0)), TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(1))->lifecycle, TrackLifecycle::Confirmed);
}

// ---------------------------------------------------------------------------
// G. Invalid measurements
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, G_InvalidMeasurements)
{
  MarkerTrackManager mgr;
  const Timestamp t0 = seconds_to_timestamp(1.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_meas(1, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  const DirectPoseState before = mgr.track(id_of(1))->ekf.state();

  MapMarkerMeasurement bad = make_meas(1, t0, Vec3d(1, 0, 1), quat_identity());
  bad.pose_valid = false;
  EXPECT_EQ(
    mgr.apply_measurement(id_of(1), bad), TrackManagerStatus::InvalidMeasurement);

  bad = make_meas(1, t0, Vec3d(1, 0, 1), quat_identity());
  bad.covariance_valid = false;
  EXPECT_EQ(
    mgr.apply_measurement(id_of(1), bad), TrackManagerStatus::InvalidMeasurement);

  EXPECT_EQ(
    mgr.create_track(id_of(1), make_meas(1, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::TrackExists);

  EXPECT_NEAR(cv::norm(mgr.track(id_of(1))->ekf.state().p - before.p), 0.0, 0.0);
}

// ---------------------------------------------------------------------------
// H. Duplicate observations
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, H_DuplicateObservations)
{
  MarkerTrackManager mgr;
  const Timestamp t0 = seconds_to_timestamp(4.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_meas(1, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);

  // Second correction at same stamp → duplicate reject.
  EXPECT_EQ(
    mgr.apply_measurement(
      id_of(1), make_meas(1, t0, Vec3d(0.1, 0, 1), quat_identity())),
    TrackManagerStatus::DuplicateObservation);
  EXPECT_EQ(mgr.track(id_of(1))->accepted_observation_count, 1);
  EXPECT_EQ(mgr.track(id_of(1))->rejected_measurement_count, 1);

  // New stamp OK.
  ASSERT_EQ(
    mgr.apply_measurement(
      id_of(1),
      make_meas(1, seconds_to_timestamp(4.1), Vec3d(0.05, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(1))->accepted_observation_count, 2);
}

// ---------------------------------------------------------------------------
// I. Revisit behavior
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, I_RevisitBehavior)
{
  TrackManagerConfig cfg;
  cfg.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.confirmation_accepted_count = 2;
  cfg.process_noise.s_p = kProvisionalSp_m2_per_s;
  cfg.process_noise.s_theta = kProvisionalStheta_rad2_per_s;
  MarkerTrackManager mgr(cfg);

  const Vec3d p_gt(1.5, -0.5, 0.8);
  const Quatd q_gt = quat_from_axis_angle(Vec3d(0, 0, 1), 0.2);
  const Timestamp t0 = seconds_to_timestamp(0.0);
  ASSERT_EQ(
    mgr.create_track(id_of(7), make_meas(7, t0, p_gt, q_gt)),
    TrackManagerStatus::Ok);
  ASSERT_EQ(
    mgr.apply_measurement(
      id_of(7), make_meas(7, seconds_to_timestamp(0.1), p_gt, q_gt)),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(7))->lifecycle, TrackLifecycle::Confirmed);

  // Unobserved interval.
  ASSERT_EQ(
    mgr.predict(id_of(7), seconds_to_timestamp(30.0)), TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(7))->lifecycle, TrackLifecycle::Confirmed);
  EXPECT_TRUE(mgr.has_track(id_of(7)));

  // Revisit — same identity continues.
  ASSERT_EQ(
    mgr.apply_measurement(
      id_of(7),
      make_meas(7, seconds_to_timestamp(30.0), Vec3d(1.51, -0.49, 0.81), q_gt)),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(7))->identity, id_of(7));
  EXPECT_LT(cv::norm(mgr.track(id_of(7))->ekf.state().p - p_gt), 0.1);

  std::ofstream f(evidence_path("revisit_results.csv"));
  f << "accepted_count,lifecycle,pos_err,last_accepted,state_stamp\n";
  const auto * tr = mgr.track(id_of(7));
  f << tr->accepted_observation_count << ","
    << static_cast<int>(tr->lifecycle) << ","
    << cv::norm(tr->ekf.state().p - p_gt) << ","
    << tr->last_accepted_stamp << "," << tr->ekf.state().stamp << "\n";
}

// ---------------------------------------------------------------------------
// J. Reset and removal
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, J_ResetAndRemoval)
{
  MarkerTrackManager mgr;
  const Timestamp t0 = seconds_to_timestamp(1.0);
  ASSERT_EQ(
    mgr.create_track(id_of(1), make_meas(1, t0, Vec3d(0, 0, 0), quat_identity())),
    TrackManagerStatus::Ok);
  ASSERT_EQ(
    mgr.create_track(id_of(2), make_meas(2, t0, Vec3d(1, 0, 0), quat_identity())),
    TrackManagerStatus::Ok);
  ASSERT_EQ(mgr.remove_track(id_of(1)), TrackManagerStatus::Ok);
  EXPECT_FALSE(mgr.has_track(id_of(1)));
  EXPECT_TRUE(mgr.has_track(id_of(2)));
  EXPECT_EQ(mgr.remove_track(id_of(1)), TrackManagerStatus::TrackNotFound);
  mgr.clear();
  EXPECT_TRUE(mgr.empty());
}

// ---------------------------------------------------------------------------
// K. Multi-marker numerical sequence
// ---------------------------------------------------------------------------
TEST(VmtMarkerTrackManager, K_MultiMarkerNumericalSequence)
{
  TrackManagerConfig cfg;
  cfg.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.confirmation_accepted_count = 2;
  cfg.process_noise.s_p = kProvisionalSp_m2_per_s;
  cfg.process_noise.s_theta = kProvisionalStheta_rad2_per_s;
  MarkerTrackManager mgr(cfg);

  struct MarkerGt
  {
    int id;
    Vec3d p;
    Quatd q;
  };
  const std::vector<MarkerGt> gts = {
    {10, Vec3d(1, 0, 0.5), quat_identity()},
    {20, Vec3d(0, 1.5, 0.6), quat_from_axis_angle(Vec3d(0, 0, 1), 0.4)},
    {30, Vec3d(-1, -0.5, 0.7), quat_from_axis_angle(Vec3d(0, 1, 0), 0.3)},
  };

  std::mt19937 rng(11);
  std::normal_distribution<double> Np(0.0, 0.02);

  std::ofstream life(evidence_path("track_lifecycle_sequence.csv"));
  life << "k,t,marker_id,event,lifecycle,accepted,rejected,pos_err,rot_err_deg\n";

  std::ofstream stats(evidence_path("multi_marker_error_stats.csv"));
  stats << "k,t,marker_id,pos_err,rot_err_deg,accepted_count\n";

  // Init all at t=0.
  for (const auto & g : gts) {
    ASSERT_EQ(
      mgr.create_track(
        id_of(g.id), make_meas(g.id, seconds_to_timestamp(0.0), g.p, g.q)),
      TrackManagerStatus::Ok);
    life << "0,0," << g.id << ",create,"
         << static_cast<int>(mgr.track(id_of(g.id))->lifecycle) << ",1,0,0,0\n";
  }

  // Staggered observation schedules over 20 steps.
  for (int k = 1; k <= 20; ++k) {
    const double t = 0.2 * k;
    const Timestamp tk = seconds_to_timestamp(t);
    for (std::size_t mi = 0; mi < gts.size(); ++mi) {
      const auto & g = gts[mi];
      // Marker 10 every step; 20 every 2; 30 every 3; gap for 20 during 8–12.
      bool observe = false;
      if (g.id == 10) {
        observe = true;
      } else if (g.id == 20) {
        observe = (k % 2 == 0) && !(k >= 8 && k <= 12);
      } else {
        observe = (k % 3 == 0);
      }

      if (!observe) {
        ASSERT_EQ(mgr.predict(id_of(g.id), tk), TrackManagerStatus::Ok);
        life << k << "," << t << "," << g.id << ",predict,"
             << static_cast<int>(mgr.track(id_of(g.id))->lifecycle) << ","
             << mgr.track(id_of(g.id))->accepted_observation_count << ","
             << mgr.track(id_of(g.id))->rejected_measurement_count << ",,\n";
        continue;
      }

      const Vec3d p_m(g.p[0] + Np(rng), g.p[1] + Np(rng), g.p[2] + Np(rng));
      ASSERT_EQ(
        mgr.apply_measurement(id_of(g.id), make_meas(g.id, tk, p_m, g.q)),
        TrackManagerStatus::Ok);
      const auto * tr = mgr.track(id_of(g.id));
      const double pe = cv::norm(tr->ekf.state().p - g.p);
      const double re = quat_angle_deg(tr->ekf.state().q, g.q);
      life << k << "," << t << "," << g.id << ",correct,"
           << static_cast<int>(tr->lifecycle) << ","
           << tr->accepted_observation_count << ","
           << tr->rejected_measurement_count << "," << pe << "," << re << "\n";
      stats << k << "," << t << "," << g.id << "," << pe << "," << re << ","
            << tr->accepted_observation_count << "\n";
    }
  }

  // All three retained; independent estimates near GT.
  for (const auto & g : gts) {
    ASSERT_TRUE(mgr.has_track(id_of(g.id)));
    EXPECT_EQ(mgr.track(id_of(g.id))->lifecycle, TrackLifecycle::Confirmed);
    EXPECT_LT(cv::norm(mgr.track(id_of(g.id))->ekf.state().p - g.p), 0.15);
    EXPECT_GT(mgr.track(id_of(g.id))->accepted_observation_count, 1);
  }
  // Marker 20 had a gap but was retained.
  EXPECT_GE(mgr.track(id_of(20))->accepted_observation_count, 4);

  std::ofstream hist(evidence_path("observation_history_diagnostics.csv"));
  hist << "marker_id,first_accepted,last_accepted,last_decoded,accepted,rejected,"
          "lifecycle\n";
  for (const auto & g : gts) {
    const auto * tr = mgr.track(id_of(g.id));
    hist << g.id << "," << tr->first_accepted_stamp << ","
         << tr->last_accepted_stamp << "," << tr->last_decoded_stamp << ","
         << tr->accepted_observation_count << ","
         << tr->rejected_measurement_count << ","
         << static_cast<int>(tr->lifecycle) << "\n";
  }
}
