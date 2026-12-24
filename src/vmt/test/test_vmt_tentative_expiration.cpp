// VMT-IMPL-A8b5a — Tentative unsupported-age expiration.

#include "marker_track_manager.hpp"
#include "nav_timestamp.hpp"
#include "pose_candidate_set.hpp"
#include "quat_math.hpp"
#include "vmt_processor.hpp"

#include <gtest/gtest.h>
#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <string>
#include <vector>

using namespace vmt;

namespace
{

constexpr int kDict = cv::aruco::DICT_4X4_50;

MarkerIdentity id_of(int mid)
{
  return MarkerIdentity{kDict, mid};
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

PoseCandidateSet singleton_set(const MapMarkerMeasurement & m)
{
  PoseCandidateSet set;
  set.identity = id_of(m.marker_id);
  set.stamp = m.stamp;
  PoseCandidateItem item;
  item.candidate_index = 0;
  item.measurement = m;
  set.candidates.push_back(item);
  return set;
}

TrackManagerConfig expiring_cfg(double age_s = 5.0)
{
  TrackManagerConfig cfg;
  cfg.confirmation.policy = vmt::ConfirmationPolicy::LegacyCount;
  cfg.confirmation_accepted_count = 100;  // stay Tentative
  cfg.candidate_selection.confirmation_accepted_count = 100;
  cfg.candidate_selection.require_disambiguation_if_init_ambiguous = false;
  cfg.candidate_selection.enable_nis_gate = false;
  cfg.tentative_expiration_enabled = true;
  cfg.tentative_max_unsupported_age_s = age_s;
  return cfg;
}

}  // namespace

// A: Tentative expires after configured unsupported interval.
TEST(VmtTentativeExpiration, A_ExpiresAtTimeout)
{
  MarkerTrackManager mgr(expiring_cfg(5.0));
  const Timestamp t0 = seconds_to_timestamp(10.0);
  ASSERT_EQ(
    mgr.create_track(id_of(17), make_meas(17, t0, Vec3d(1, 2, 3), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_TRUE(mgr.has_track(id_of(17)));

  auto early = mgr.expire_tentative_tracks(seconds_to_timestamp(14.999));
  EXPECT_TRUE(early.empty());
  EXPECT_TRUE(mgr.has_track(id_of(17)));

  auto at = mgr.expire_tentative_tracks(seconds_to_timestamp(15.0));
  ASSERT_EQ(at.size(), 1u);
  EXPECT_EQ(at[0].identity.marker_id, 17);
  EXPECT_NEAR(at[0].unsupported_age_s, 5.0, 1e-9);
  EXPECT_STREQ(at[0].reason, "tentative_unsupported_timeout");
  EXPECT_FALSE(mgr.has_track(id_of(17)));
}

// B: Remains before deadline.
TEST(VmtTentativeExpiration, B_RemainsBeforeDeadline)
{
  MarkerTrackManager mgr(expiring_cfg(5.0));
  const Timestamp t0 = seconds_to_timestamp(1.0);
  ASSERT_EQ(
    mgr.create_track(id_of(3), make_meas(3, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_TRUE(
    mgr.expire_tentative_tracks(seconds_to_timestamp(5.999)).empty());
  EXPECT_TRUE(mgr.has_track(id_of(3)));
}

// C: Accepted observation refreshes support stamp.
TEST(VmtTentativeExpiration, C_AcceptRefreshesSupport)
{
  MarkerTrackManager mgr(expiring_cfg(5.0));
  const Timestamp t0 = seconds_to_timestamp(0.0);
  ASSERT_EQ(
    mgr.create_track(id_of(7), make_meas(7, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);

  const Timestamp t_acc = seconds_to_timestamp(4.0);
  ObservationProcessResult r;
  auto set = singleton_set(make_meas(7, t_acc, Vec3d(0.01, 0, 1), quat_identity()));
  ASSERT_EQ(mgr.process_observation(set, r), ObservationProcessStatus::Applied);
  EXPECT_TRUE(r.observation_accepted);

  // 4 s after refresh → still within 5 s from last accept.
  EXPECT_TRUE(
    mgr.expire_tentative_tracks(seconds_to_timestamp(8.999)).empty());
  EXPECT_TRUE(mgr.has_track(id_of(7)));
  // 5 s after refresh → expires.
  ASSERT_EQ(mgr.expire_tentative_tracks(seconds_to_timestamp(9.0)).size(), 1u);
}

// D: Rejected observations do not refresh support.
TEST(VmtTentativeExpiration, D_RejectDoesNotRefresh)
{
  MarkerTrackManager mgr(expiring_cfg(5.0));
  mgr.set_config([&] {
    auto c = expiring_cfg(5.0);
    c.candidate_selection.enable_nis_gate = true;
    c.candidate_selection.nis_threshold = 0.01;  // force reject
    c.measurement_gate.enable_nis_gate = true;
    c.measurement_gate.nis_threshold = 0.01;
    return c;
  }());

  const Timestamp t0 = seconds_to_timestamp(0.0);
  ASSERT_EQ(
    mgr.create_track(
      id_of(7), make_meas(7, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);

  // Far measurement → gate reject; last_accepted stays t0.
  ObservationProcessResult r;
  auto set = singleton_set(
    make_meas(7, seconds_to_timestamp(3.0), Vec3d(10, 10, 10), quat_identity()));
  ASSERT_EQ(
    mgr.process_observation(set, r),
    ObservationProcessStatus::AllCandidatesRejected);
  EXPECT_TRUE(r.observation_rejected);
  EXPECT_EQ(mgr.track(id_of(7))->last_accepted_stamp, t0);

  ASSERT_EQ(
    mgr.expire_tentative_tracks(seconds_to_timestamp(5.0)).size(), 1u);
  EXPECT_FALSE(mgr.has_track(id_of(7)));
}

// E: Decoded-only (note_decoded) does not refresh.
TEST(VmtTentativeExpiration, E_DecodedOnlyDoesNotRefresh)
{
  MarkerTrackManager mgr(expiring_cfg(5.0));
  const Timestamp t0 = seconds_to_timestamp(0.0);
  ASSERT_EQ(
    mgr.create_track(
      id_of(7), make_meas(7, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  ASSERT_EQ(
    mgr.note_decoded_observation(id_of(7), seconds_to_timestamp(4.0)),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(7))->last_accepted_stamp, t0);
  ASSERT_EQ(
    mgr.expire_tentative_tracks(seconds_to_timestamp(5.0)).size(), 1u);
}

// F: Confirmed tracks exempt across long gaps.
TEST(VmtTentativeExpiration, F_ConfirmedExempt)
{
  TrackManagerConfig cfg = expiring_cfg(1.0);
  cfg.confirmation_accepted_count = 1;
  cfg.candidate_selection.confirmation_accepted_count = 1;
  MarkerTrackManager mgr(cfg);
  const Timestamp t0 = seconds_to_timestamp(0.0);
  ASSERT_EQ(
    mgr.create_track(
      id_of(7), make_meas(7, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  ASSERT_EQ(mgr.track(id_of(7))->lifecycle, TrackLifecycle::Confirmed);

  EXPECT_TRUE(
    mgr.expire_tentative_tracks(seconds_to_timestamp(1000.0)).empty());
  EXPECT_TRUE(mgr.has_track(id_of(7)));
  const Timestamp ekf_stamp = mgr.track(id_of(7))->ekf.state().stamp;
  EXPECT_EQ(ekf_stamp, t0);  // H: expiration does not advance EKF
}

CameraCalibration make_blank_calib(int w, int h, double f)
{
  CameraCalibration c;
  c.K = cv::Matx33d(f, 0, w * 0.5, 0, f, h * 0.5, 0, 0, 1);
  c.distortion_model = DistortionModel::None;
  c.image_width = w;
  c.image_height = h;
  return c;
}

// G + processor: expiration on valid empty frames.
TEST(VmtTentativeExpiration, G_EmptyFrameExpires)
{
  const CameraCalibration calib = make_blank_calib(320, 240, 400.0);

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = 0.2;
  cfg.track_manager = expiring_cfg(5.0);
  VmtProcessor proc(cfg);

  const Timestamp t0 = seconds_to_timestamp(1.0);
  ASSERT_EQ(
    proc.tracks().create_track(
      id_of(17), make_meas(17, t0, Vec3d(1, 0, 2), quat_identity())),
    TrackManagerStatus::Ok);

  cv::Mat blank(240, 320, CV_8UC1, cv::Scalar(200));
  CameraPose cam;
  cam.stamp = seconds_to_timestamp(6.0);
  cam.p_MC = Vec3d(0, 0, 0);
  cam.q_MC = quat_identity();
  FrameProcessResult fr;
  ASSERT_EQ(
    proc.process_frame(blank, cam.stamp, calib, cam, fr), FrameStatus::Ok);
  EXPECT_EQ(fr.decoded_count, 0);
  EXPECT_EQ(fr.expired_tentative_count, 1);
  ASSERT_EQ(fr.expired_tracks.size(), 1u);
  EXPECT_EQ(fr.expired_tracks[0].identity.marker_id, 17);
  EXPECT_FALSE(proc.tracks().has_track(id_of(17)));
}

// H covered in F (EKF stamp unchanged). Explicit:
TEST(VmtTentativeExpiration, H_ExpirationDoesNotPredict)
{
  MarkerTrackManager mgr(expiring_cfg(5.0));
  const Timestamp t0 = seconds_to_timestamp(2.0);
  ASSERT_EQ(
    mgr.create_track(
      id_of(9), make_meas(9, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  const Timestamp before = mgr.track(id_of(9))->ekf.state().stamp;
  mgr.expire_tentative_tracks(seconds_to_timestamp(4.0));  // not yet
  EXPECT_EQ(mgr.track(id_of(9))->ekf.state().stamp, before);
}

// I: Out-of-order / repeated frames do not mutate via processor.
TEST(VmtTentativeExpiration, I_InvalidFramesDoNotExpire)
{
  const CameraCalibration calib = make_blank_calib(160, 120, 200.0);

  VmtProcessorConfig cfg = make_provisional_processor_config();
  cfg.marker_side_length = 0.2;
  cfg.track_manager = expiring_cfg(1.0);
  VmtProcessor proc(cfg);

  const Timestamp t0 = seconds_to_timestamp(1.0);
  ASSERT_EQ(
    proc.tracks().create_track(
      id_of(17), make_meas(17, t0, Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);

  cv::Mat blank(120, 160, CV_8UC1, cv::Scalar(180));
  CameraPose cam;
  cam.stamp = seconds_to_timestamp(1.5);
  cam.p_MC = Vec3d(0, 0, 0);
  cam.q_MC = quat_identity();
  FrameProcessResult fr;
  ASSERT_EQ(
    proc.process_frame(blank, cam.stamp, calib, cam, fr), FrameStatus::Ok);

  // Repeated stamp — rejected, track still present (age 0.5 < 1.0).
  FrameProcessResult fr2;
  EXPECT_EQ(
    proc.process_frame(blank, cam.stamp, calib, cam, fr2),
    FrameStatus::RepeatedFrameStamp);
  EXPECT_TRUE(proc.tracks().has_track(id_of(17)));
  EXPECT_EQ(fr2.expired_tentative_count, 0);

  // Out of order — rejected.
  cam.stamp = seconds_to_timestamp(1.0);
  FrameProcessResult fr3;
  EXPECT_EQ(
    proc.process_frame(blank, cam.stamp, calib, cam, fr3),
    FrameStatus::OutOfOrderFrame);
  EXPECT_TRUE(proc.tracks().has_track(id_of(17)));
}

// J: Multiple tracks expire independently.
TEST(VmtTentativeExpiration, J_IndependentExpiration)
{
  MarkerTrackManager mgr(expiring_cfg(5.0));
  ASSERT_EQ(
    mgr.create_track(
      id_of(1),
      make_meas(1, seconds_to_timestamp(0.0), Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  ASSERT_EQ(
    mgr.create_track(
      id_of(2),
      make_meas(2, seconds_to_timestamp(3.0), Vec3d(1, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);

  auto mid = mgr.expire_tentative_tracks(seconds_to_timestamp(5.0));
  ASSERT_EQ(mid.size(), 1u);
  EXPECT_EQ(mid[0].identity.marker_id, 1);
  EXPECT_TRUE(mgr.has_track(id_of(2)));

  auto late = mgr.expire_tentative_tracks(seconds_to_timestamp(8.0));
  ASSERT_EQ(late.size(), 1u);
  EXPECT_EQ(late[0].identity.marker_id, 2);
}

// K: Reinit after expiration with fresh lifecycle.
TEST(VmtTentativeExpiration, K_ReinitAfterExpire)
{
  MarkerTrackManager mgr(expiring_cfg(5.0));
  const Timestamp t0 = seconds_to_timestamp(0.0);
  ASSERT_EQ(
    mgr.create_track(
      id_of(17), make_meas(17, t0, Vec3d(1, 2, 6), quat_identity())),
    TrackManagerStatus::Ok);
  mgr.track_mutable(id_of(17))->accepted_observation_count = 7;
  mgr.track_mutable(id_of(17))->init_was_ambiguous = true;

  ASSERT_EQ(
    mgr.expire_tentative_tracks(seconds_to_timestamp(5.0)).size(), 1u);

  ObservationProcessResult r;
  auto set = singleton_set(
    make_meas(17, seconds_to_timestamp(6.0), Vec3d(2, 2, 5), quat_identity()));
  ASSERT_EQ(mgr.process_observation(set, r), ObservationProcessStatus::Initialized);
  ASSERT_TRUE(mgr.has_track(id_of(17)));
  const MarkerTrack * t = mgr.track(id_of(17));
  EXPECT_EQ(t->lifecycle, TrackLifecycle::Tentative);
  EXPECT_EQ(t->accepted_observation_count, 1);
  EXPECT_FALSE(t->init_was_ambiguous);
  EXPECT_EQ(t->last_accepted_stamp, seconds_to_timestamp(6.0));
}

// L: Disabled preserves indefinite retention.
TEST(VmtTentativeExpiration, L_DisabledPreserves)
{
  TrackManagerConfig cfg = expiring_cfg(1.0);
  cfg.tentative_expiration_enabled = false;
  MarkerTrackManager mgr(cfg);
  ASSERT_EQ(
    mgr.create_track(
      id_of(17),
      make_meas(17, seconds_to_timestamp(0.0), Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_TRUE(
    mgr.expire_tentative_tracks(seconds_to_timestamp(100.0)).empty());
  EXPECT_TRUE(mgr.has_track(id_of(17)));
}

// Synthetic ID-17 lifecycle reproduction (not full image replay).
TEST(VmtTentativeExpiration, Id17SyntheticLifecycle)
{
  // A8b5: init at t=120.704, reject at 178.624, retained until end without policy.
  // With 5 s expiration, track dies at 125.704 without further accepts.
  MarkerTrackManager mgr(expiring_cfg(5.0));
  const Timestamp t_init = seconds_to_timestamp(120.704);
  ASSERT_EQ(
    mgr.create_track(
      id_of(17),
      make_meas(17, t_init, Vec3d(31.9, -8.0, 6.2), quat_identity())),
    TrackManagerStatus::Ok);
  EXPECT_EQ(mgr.track(id_of(17))->lifecycle, TrackLifecycle::Tentative);

  // Rejected revisit must not extend life.
  mgr.set_config([&] {
    auto c = expiring_cfg(5.0);
    c.candidate_selection.enable_nis_gate = true;
    c.candidate_selection.nis_threshold = 0.01;
    c.measurement_gate.enable_nis_gate = true;
    c.measurement_gate.nis_threshold = 0.01;
    return c;
  }());
  ObservationProcessResult r;
  auto set = singleton_set(make_meas(
    17, seconds_to_timestamp(123.0), Vec3d(40, 0, 10), quat_identity()));
  EXPECT_EQ(
    mgr.process_observation(set, r),
    ObservationProcessStatus::AllCandidatesRejected);

  auto expired = mgr.expire_tentative_tracks(seconds_to_timestamp(125.704));
  ASSERT_EQ(expired.size(), 1u);
  EXPECT_EQ(expired[0].identity.marker_id, 17);
  EXPECT_FALSE(mgr.has_track(id_of(17)));

  // Later false detection may birth a new provisional track.
  mgr.set_config(expiring_cfg(5.0));
  ObservationProcessResult r2;
  auto set2 = singleton_set(make_meas(
    17, seconds_to_timestamp(178.624), Vec3d(31.9, -8.0, 6.2), quat_identity()));
  ASSERT_EQ(
    mgr.process_observation(set2, r2), ObservationProcessStatus::Initialized);
  EXPECT_EQ(mgr.track(id_of(17))->accepted_observation_count, 1);
}

// P: clear() still works (clock-reset path uses clear).
TEST(VmtTentativeExpiration, P_ClearStillWorks)
{
  MarkerTrackManager mgr(expiring_cfg(5.0));
  ASSERT_EQ(
    mgr.create_track(
      id_of(17),
      make_meas(17, seconds_to_timestamp(0.0), Vec3d(0, 0, 1), quat_identity())),
    TrackManagerStatus::Ok);
  mgr.clear();
  EXPECT_TRUE(mgr.empty());
}
