// NAM-A3.4b Gate A: mapped-track lifecycle in the unified visual-track registry.

#include "nam_config.hpp"
#include "visual/candidate_track_registry.hpp"
#include "visual/visual_frontend.hpp"

#include <gtest/gtest.h>

#include <opencv2/imgproc.hpp>

#include <cmath>
#include <vector>

namespace
{

using nam::FeatureManagementConfig;
using nam::LandmarkId;
using nam::visual::AssociateStatus;
using nam::visual::CandidateTrackRegistry;
using nam::visual::FeatureTrackingResult;
using nam::visual::MappedTrack;
using nam::visual::MappedTrackState;
using nam::visual::TrackId;
using nam::visual::TrackingBatchResult;
using nam::visual::TrackingBatchStatus;
using nam::visual::TrackingRejectionReason;

std::vector<TrackId> admit(CandidateTrackRegistry & reg, int n)
{
  std::vector<nam::visual::DetectedFeature> det;
  for (int i = 0; i < n; ++i) {
    det.push_back({20.0 + 10.0 * i, 30.0, 1.f});
  }
  return reg.admit_detections(det, 1000, 1, "cam");
}

AssociateStatus associate(
  CandidateTrackRegistry & reg, TrackId tid, LandmarkId lid)
{
  return reg.associate_candidate_to_landmark(tid, lid, true);
}

TrackingBatchResult batch_of(
  TrackId id, TrackingRejectionReason reason, double u = 0.0, double v = 0.0)
{
  TrackingBatchResult batch;
  batch.status = TrackingBatchStatus::Ok;
  FeatureTrackingResult f;
  f.id = id;
  f.reason = reason;
  f.u_curr = u;
  f.v_curr = v;
  batch.features.push_back(f);
  return batch;
}

std::vector<TrackId> batch_ids(const CandidateTrackRegistry & reg)
{
  std::vector<TrackId> ids;
  for (const auto & f : reg.tracking_batch()) {
    ids.push_back(f.id);
  }
  return ids;
}

}  // namespace

TEST(NamA34bMappedTracks, ValidAssociationKeepsTrackIdAndState)
{
  CandidateTrackRegistry reg;
  const auto ids = admit(reg, 2);

  ASSERT_EQ(associate(reg, ids[0], 7), AssociateStatus::Ok);

  const MappedTrack * m = reg.find_mapped(ids[0]);
  ASSERT_NE(m, nullptr);
  EXPECT_EQ(m->id, ids[0]);
  EXPECT_EQ(m->landmark_id, 7u);
  EXPECT_EQ(m->state, MappedTrackState::ActiveMapped);
  EXPECT_DOUBLE_EQ(m->u, 20.0);
  EXPECT_DOUBLE_EQ(m->v, 30.0);
  EXPECT_EQ(m->first_stamp, 1000u);
  EXPECT_EQ(m->latest_stamp, 1000u);
  EXPECT_EQ(m->calibration_generation, 1u);
  EXPECT_EQ(m->optical_frame, "cam");
  ASSERT_EQ(m->history.size(), 1u);
  EXPECT_TRUE(std::isnan(m->last_predicted_u));
  EXPECT_TRUE(std::isnan(m->last_predicted_v));

  EXPECT_EQ(reg.find_mapped_by_landmark(7), m);
  EXPECT_TRUE(reg.landmark_claimed(7));
  EXPECT_EQ(reg.find(ids[0]), nullptr);
  EXPECT_EQ(reg.active_count(), 1u);
  ASSERT_EQ(reg.active_mapped_tracks().size(), 1u);
  EXPECT_TRUE(reg.lost_mapped_tracks().empty());
  EXPECT_EQ(reg.diagnostics().active_mapped_count, 1u);
  EXPECT_EQ(reg.diagnostics().total_retired, 0u);
}

TEST(NamA34bMappedTracks, RejectedAssociationsLeaveRegistryUnchanged)
{
  CandidateTrackRegistry reg;
  const auto ids = admit(reg, 2);

  EXPECT_EQ(associate(reg, 0, 7), AssociateStatus::InvalidInput);
  EXPECT_EQ(associate(reg, ids[0], 0), AssociateStatus::InvalidInput);
  EXPECT_EQ(associate(reg, 999, 7), AssociateStatus::UnknownTrack);
  EXPECT_EQ(
    reg.associate_candidate_to_landmark(ids[0], 7, false),
    AssociateStatus::UnknownLandmark);
  EXPECT_NE(reg.find(ids[0]), nullptr);
  EXPECT_FALSE(reg.landmark_claimed(7));
  EXPECT_EQ(reg.find_mapped_by_landmark(7), nullptr);

  // Existence is the caller's claim: any nonzero LandmarkId is accepted.
  EXPECT_EQ(associate(reg, ids[0], 123456789u), AssociateStatus::Ok);
  EXPECT_EQ(associate(reg, ids[0], 8), AssociateStatus::AlreadyMapped);
  reg.mark_mapped_lost(ids[0], TrackingRejectionReason::ForwardTrackingFailed);
  EXPECT_EQ(associate(reg, ids[0], 8), AssociateStatus::AlreadyMapped);
  EXPECT_FALSE(reg.landmark_claimed(8));
}

TEST(NamA34bMappedTracks, DuplicateLandmarkClaimRejected)
{
  CandidateTrackRegistry reg;
  const auto ids = admit(reg, 2);
  ASSERT_EQ(associate(reg, ids[0], 7), AssociateStatus::Ok);

  EXPECT_EQ(associate(reg, ids[1], 7), AssociateStatus::LandmarkAlreadyClaimed);
  EXPECT_NE(reg.find(ids[1]), nullptr);

  // A lost track still owns its landmark.
  reg.mark_mapped_lost(ids[0], TrackingRejectionReason::ForwardTrackingFailed);
  EXPECT_EQ(associate(reg, ids[1], 7), AssociateStatus::LandmarkAlreadyClaimed);
  EXPECT_EQ(reg.find_mapped_by_landmark(7)->id, ids[0]);
}

TEST(NamA34bMappedTracks, ActiveMappedIsTrackedWithStableTrackId)
{
  CandidateTrackRegistry reg;
  const auto ids = admit(reg, 2);
  ASSERT_EQ(associate(reg, ids[0], 7), AssociateStatus::Ok);
  reg.promote_new_tracks();

  EXPECT_EQ(batch_ids(reg), (std::vector<TrackId>{ids[0], ids[1]}));

  reg.apply_tracking_results(
    batch_of(ids[0], TrackingRejectionReason::Accepted, 21.5, 29.0), 2000, 1);
  const MappedTrack * m = reg.find_mapped(ids[0]);
  ASSERT_NE(m, nullptr);
  EXPECT_EQ(m->id, ids[0]);
  EXPECT_EQ(m->landmark_id, 7u);
  EXPECT_DOUBLE_EQ(m->u, 21.5);
  EXPECT_DOUBLE_EQ(m->v, 29.0);
  EXPECT_DOUBLE_EQ(m->u_prev, 20.0);
  EXPECT_DOUBLE_EQ(m->v_prev, 30.0);
  EXPECT_EQ(m->latest_stamp, 2000u);
  EXPECT_EQ(m->successful_observations, 2u);
  EXPECT_EQ(m->history.size(), 2u);
  EXPECT_EQ(reg.diagnostics().mapped_tracked_success, 1u);
  EXPECT_EQ(reg.diagnostics().tracked_success, 0u);

  // New detections never reuse a mapped TrackId.
  for (TrackId id : admit(reg, 3)) {
    EXPECT_NE(id, ids[0]);
  }
}

TEST(NamA34bMappedTracks, TrackingRejectLosesTrackButKeepsAssociation)
{
  CandidateTrackRegistry reg;
  const auto ids = admit(reg, 1);
  ASSERT_EQ(associate(reg, ids[0], 7), AssociateStatus::Ok);

  reg.apply_tracking_results(
    batch_of(ids[0], TrackingRejectionReason::ForwardBackwardRejected), 2000, 1);

  const MappedTrack * m = reg.find_mapped(ids[0]);
  ASSERT_NE(m, nullptr);
  EXPECT_EQ(m->state, MappedTrackState::LostMapped);
  EXPECT_EQ(m->last_reject, TrackingRejectionReason::ForwardBackwardRejected);
  EXPECT_EQ(m->landmark_id, 7u);
  EXPECT_EQ(m->latest_stamp, 1000u);
  EXPECT_TRUE(reg.landmark_claimed(7));
  EXPECT_EQ(reg.find_mapped_by_landmark(7), m);
  EXPECT_TRUE(reg.active_mapped_tracks().empty());
  ASSERT_EQ(reg.lost_mapped_tracks().size(), 1u);
  EXPECT_TRUE(reg.tracking_batch().empty());
  EXPECT_EQ(reg.diagnostics().mapped_lost_this_frame, 1u);
  EXPECT_EQ(reg.diagnostics().total_mapped_retired, 0u);

  // Late results for a lost track are ignored.
  reg.apply_tracking_results(
    batch_of(ids[0], TrackingRejectionReason::Accepted, 99.0, 99.0), 3000, 1);
  EXPECT_EQ(reg.find_mapped(ids[0])->state, MappedTrackState::LostMapped);
  EXPECT_DOUBLE_EQ(reg.find_mapped(ids[0])->u, 20.0);
}

TEST(NamA34bMappedTracks, ReactivateLostTrack)
{
  CandidateTrackRegistry reg;
  const auto ids = admit(reg, 1);
  ASSERT_EQ(associate(reg, ids[0], 7), AssociateStatus::Ok);

  reg.mark_mapped_lost(ids[0], TrackingRejectionReason::ForwardTrackingFailed);
  EXPECT_EQ(reg.lost_mapped_count(), 1u);
  reg.reactivate_mapped(ids[0]);

  const MappedTrack * m = reg.find_mapped(ids[0]);
  ASSERT_NE(m, nullptr);
  EXPECT_EQ(m->state, MappedTrackState::ActiveMapped);
  EXPECT_EQ(m->last_reject, TrackingRejectionReason::Accepted);
  EXPECT_EQ(m->landmark_id, 7u);
  EXPECT_EQ(batch_ids(reg), std::vector<TrackId>{ids[0]});

  reg.reactivate_mapped(999);
  reg.mark_mapped_lost(999, TrackingRejectionReason::ForwardTrackingFailed);
  EXPECT_EQ(reg.active_mapped_count(), 1u);
}

TEST(NamA34bMappedTracks, RetireLandmarkRemovesAssociation)
{
  CandidateTrackRegistry reg;
  const auto ids = admit(reg, 3);
  ASSERT_EQ(associate(reg, ids[0], 7), AssociateStatus::Ok);
  ASSERT_EQ(associate(reg, ids[1], 8), AssociateStatus::Ok);
  reg.mark_mapped_lost(ids[1], TrackingRejectionReason::ForwardTrackingFailed);

  reg.retire_landmark(999);
  EXPECT_EQ(reg.diagnostics().total_mapped_retired, 0u);

  reg.retire_landmark(7);
  reg.retire_landmark(8);
  EXPECT_EQ(reg.find_mapped(ids[0]), nullptr);
  EXPECT_EQ(reg.find_mapped(ids[1]), nullptr);
  EXPECT_FALSE(reg.landmark_claimed(7));
  EXPECT_FALSE(reg.landmark_claimed(8));
  EXPECT_TRUE(reg.tracking_batch().empty());
  EXPECT_EQ(reg.diagnostics().total_mapped_retired, 2u);
  EXPECT_EQ(associate(reg, ids[2], 7), AssociateStatus::Ok);
}

TEST(NamA34bMappedTracks, SyncLandmarksRetiresNonAuthoritative)
{
  CandidateTrackRegistry reg;
  const auto ids = admit(reg, 4);
  for (int i = 0; i < 3; ++i) {
    ASSERT_EQ(associate(reg, ids[i], 10 + i), AssociateStatus::Ok);
  }
  reg.mark_mapped_lost(ids[2], TrackingRejectionReason::ForwardTrackingFailed);

  reg.sync_landmarks({12, 10, 500});
  EXPECT_NE(reg.find_mapped_by_landmark(10), nullptr);
  EXPECT_EQ(reg.find_mapped_by_landmark(11), nullptr);
  ASSERT_NE(reg.find_mapped_by_landmark(12), nullptr);
  EXPECT_EQ(
    reg.find_mapped_by_landmark(12)->state, MappedTrackState::LostMapped);
  EXPECT_FALSE(reg.landmark_claimed(500));

  reg.sync_landmarks({});
  EXPECT_EQ(reg.active_mapped_count(), 0u);
  EXPECT_EQ(reg.lost_mapped_count(), 0u);
  EXPECT_EQ(reg.active_count(), 1u);  // candidates are unaffected
}

TEST(NamA34bMappedTracks, ActiveCapacityBoundsAssociationAndReactivation)
{
  FeatureManagementConfig cfg;
  cfg.Feature_max_mapped_tracks = 2;
  CandidateTrackRegistry reg(cfg);
  const auto ids = admit(reg, 4);
  ASSERT_EQ(associate(reg, ids[0], 1), AssociateStatus::Ok);
  ASSERT_EQ(associate(reg, ids[1], 2), AssociateStatus::Ok);

  EXPECT_EQ(associate(reg, ids[2], 3), AssociateStatus::CapacityExceeded);
  EXPECT_NE(reg.find(ids[2]), nullptr);
  EXPECT_FALSE(reg.landmark_claimed(3));

  // Losing a track frees an active slot; recovery must not overfill it.
  reg.mark_mapped_lost(ids[0], TrackingRejectionReason::ForwardTrackingFailed);
  ASSERT_EQ(associate(reg, ids[2], 3), AssociateStatus::Ok);
  reg.reactivate_mapped(ids[0]);
  EXPECT_EQ(reg.find_mapped(ids[0])->state, MappedTrackState::LostMapped);
  EXPECT_EQ(reg.active_mapped_count(), 2u);

  reg.retire_landmark(2);
  reg.reactivate_mapped(ids[0]);
  EXPECT_EQ(reg.find_mapped(ids[0])->state, MappedTrackState::ActiveMapped);
}

TEST(NamA34bMappedTracks, LostOverflowDropsOldestLoss)
{
  FeatureManagementConfig cfg;
  cfg.Feature_max_mapped_tracks = 2;
  CandidateTrackRegistry reg(cfg);
  const auto ids = admit(reg, 3);
  const auto lost = TrackingRejectionReason::ForwardTrackingFailed;

  // Loss order 1, 0, 2 differs from TrackId order.
  ASSERT_EQ(associate(reg, ids[0], 1), AssociateStatus::Ok);
  ASSERT_EQ(associate(reg, ids[1], 2), AssociateStatus::Ok);
  reg.mark_mapped_lost(ids[1], lost);
  reg.mark_mapped_lost(ids[0], lost);
  ASSERT_EQ(associate(reg, ids[2], 3), AssociateStatus::Ok);
  reg.mark_mapped_lost(ids[2], lost);

  EXPECT_EQ(reg.lost_mapped_count(), 2u);
  EXPECT_EQ(reg.find_mapped(ids[1]), nullptr);
  EXPECT_FALSE(reg.landmark_claimed(2));
  EXPECT_NE(reg.find_mapped(ids[0]), nullptr);
  EXPECT_NE(reg.find_mapped(ids[2]), nullptr);
  EXPECT_EQ(reg.diagnostics().total_mapped_retired, 1u);

  cfg.Feature_max_mapped_tracks = 1;
  reg.set_config(cfg);
  EXPECT_EQ(reg.lost_mapped_count(), 1u);
  EXPECT_EQ(reg.find_mapped(ids[0]), nullptr);
  EXPECT_NE(reg.find_mapped(ids[2]), nullptr);
}

TEST(NamA34bMappedTracks, MappedHistoryIsBoundedAndKeepsBirth)
{
  FeatureManagementConfig cfg;
  cfg.Feature_history_max_observations = 3;
  CandidateTrackRegistry reg(cfg);
  const auto ids = admit(reg, 1);
  ASSERT_EQ(associate(reg, ids[0], 7), AssociateStatus::Ok);

  for (nam::Timestamp t = 2000; t <= 9000; t += 1000) {
    reg.apply_tracking_results(
      batch_of(ids[0], TrackingRejectionReason::Accepted, 25.0, 30.0), t, 1);
  }
  const MappedTrack * m = reg.find_mapped(ids[0]);
  ASSERT_NE(m, nullptr);
  ASSERT_EQ(m->history.size(), 3u);
  EXPECT_EQ(m->history.front().acquisition_stamp, 1000u);
  EXPECT_EQ(m->history.back().acquisition_stamp, 9000u);
}

TEST(NamA34bMappedTracks, PredictionIsRecordedAndCleared)
{
  CandidateTrackRegistry reg;
  const auto ids = admit(reg, 2);
  ASSERT_EQ(associate(reg, ids[0], 7), AssociateStatus::Ok);

  EXPECT_FALSE(reg.set_mapped_prediction(ids[1], 1.0, 2.0));
  ASSERT_TRUE(reg.set_mapped_prediction(ids[0], 1.0, 2.0));
  EXPECT_DOUBLE_EQ(reg.find_mapped(ids[0])->last_predicted_u, 1.0);
  EXPECT_DOUBLE_EQ(reg.find_mapped(ids[0])->last_predicted_v, 2.0);

  ASSERT_TRUE(reg.set_mapped_prediction(ids[0], std::nan(""), 2.0));
  EXPECT_TRUE(std::isnan(reg.find_mapped(ids[0])->last_predicted_u));
  EXPECT_TRUE(std::isnan(reg.find_mapped(ids[0])->last_predicted_v));
}

TEST(NamA34bMappedTracks, ClearAndIncompatibleFrameResetMappedTracks)
{
  CandidateTrackRegistry reg;
  auto ids = admit(reg, 2);
  ASSERT_EQ(associate(reg, ids[0], 7), AssociateStatus::Ok);
  ASSERT_EQ(associate(reg, ids[1], 8), AssociateStatus::Ok);
  reg.mark_mapped_lost(ids[1], TrackingRejectionReason::ForwardTrackingFailed);

  // Compatible generation/frame keeps everything.
  reg.retire_incompatible(1, "cam");
  EXPECT_EQ(reg.active_mapped_count(), 1u);
  EXPECT_EQ(reg.lost_mapped_count(), 1u);

  reg.retire_incompatible(2, "cam");
  EXPECT_EQ(reg.find_mapped(ids[0]), nullptr);
  EXPECT_EQ(reg.find_mapped(ids[1]), nullptr);
  EXPECT_FALSE(reg.landmark_claimed(7));
  EXPECT_FALSE(reg.landmark_claimed(8));

  ids = admit(reg, 1);
  ASSERT_EQ(associate(reg, ids[0], 7), AssociateStatus::Ok);
  reg.retire_incompatible(1, "other_cam");
  EXPECT_FALSE(reg.landmark_claimed(7));

  const auto again = admit(reg, 1);
  ASSERT_EQ(associate(reg, again[0], 7), AssociateStatus::Ok);
  reg.clear();
  EXPECT_EQ(reg.find_mapped(again[0]), nullptr);
  EXPECT_FALSE(reg.landmark_claimed(7));
  EXPECT_GT(admit(reg, 1)[0], again[0]);
}

TEST(NamA34bMappedTracks, VisualFrontendTracksMappedAcrossFrames)
{
  cv::Mat img(240, 400, CV_8UC1);
  cv::RNG rng(3);
  rng.fill(img, cv::RNG::UNIFORM, 0, 255);
  cv::GaussianBlur(img, img, cv::Size(5, 5), 1.0);

  nam::visual::CameraFrame previous;
  previous.gray = img;
  previous.acquisition_stamp = 1000000000;
  previous.calibration_generation = 1;
  previous.optical_frame = "cam";

  FeatureManagementConfig fm;
  fm.Feature_frontend_enable = true;
  nam::visual::VisualFrontend frontend(nam::OpticalFlowConfig{}, fm);
  frontend.process_frame(nullptr, previous, {}, {});
  auto & reg = frontend.registry();
  ASSERT_GT(reg.active_count(), 0u);
  const TrackId tid = reg.active_tracks().front()->id;
  ASSERT_EQ(associate(reg, tid, 7), AssociateStatus::Ok);

  nam::visual::CameraFrame current = previous;
  current.acquisition_stamp = 1100000000;
  frontend.process_frame(&previous, current, {}, {});

  const MappedTrack * m = reg.find_mapped(tid);
  ASSERT_NE(m, nullptr);
  EXPECT_EQ(m->state, MappedTrackState::ActiveMapped);
  EXPECT_EQ(m->landmark_id, 7u);
  EXPECT_EQ(m->latest_stamp, current.acquisition_stamp);
  EXPECT_EQ(reg.diagnostics().mapped_tracked_success, 1u);
}

TEST(NamA34bMappedTracks, MappedCapacityConfigValidation)
{
  FeatureManagementConfig cfg;
  EXPECT_EQ(cfg.Feature_max_mapped_tracks, 100);
  EXPECT_TRUE(cfg.is_valid());
  cfg.Feature_max_mapped_tracks = 0;
  EXPECT_FALSE(cfg.is_valid());
  cfg.Feature_max_mapped_tracks = -1;
  EXPECT_FALSE(cfg.is_valid());
}
