/**
 * TIME-D2a: visual/keyframe publication must not depend on last cycle datatype.
 */

#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include "ekf.hpp"
#include "keyframe_types.hpp"
#include "localslam_types.hpp"
#include "parameters.hpp"
#include "post_cycle_publish.hpp"
#include "timestamp.hpp"

namespace
{

parameters make_par(bool visual)
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Attitude_update = true;
  par.Altitude_update = true;
  par.Visual_update = visual;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "euler";
  par.Pred_dt_max = 0.05;
  par.Pred_meas_max_gap_s = 60.0;
  par.Max_freq_output = 33;
  par.Sigma_w = 0.05;
  par.Sigma_a = 0.5;
  par.Sigma_att_update = 0.001;
  par.Sigma_att_yaw_update = par.Sigma_att_update;
  par.Sigma_alt_update = 0.1;
  par.Tau_r = 0.5;
  par.Tau_p = 1.0e12;
  par.Mono_cam_cc_u = 4.0;
  par.Mono_cam_cc_v = 4.0;
  par.Mono_cam_fc_u = 8.0;
  par.Mono_cam_fc_v = 8.0;
  par.Mono_cam_img_rows = 8;
  par.Mono_cam_img_cols = 8;
  par.Mono_cam_distortions = {0, 0, 0, 0, 0};
  par.Visual_init_feats_method = "img_range";
  par.Visual_update_use_anchors = false;
  par.Visual_update_use_1RANSAC_for_validation = false;
  return par;
}

DATA att(int64_t ns)
{
  DATA d;
  d.data_type = "attitude";
  d.time_ns = TimestampNs{ns, true};
  d.att.time_ns = d.time_ns;
  d.att.roll = 0.0f;
  d.att.pitch = 0.0f;
  d.att.yaw = 0.0f;
  return d;
}

DATA alt_at(int64_t ns)
{
  DATA d;
  d.data_type = "alt";
  d.time_ns = TimestampNs{ns, true};
  d.alt.time_ns = d.time_ns;
  d.alt.altitude = 1.0f;
  return d;
}

DATA frame_at(int64_t ns)
{
  DATA d;
  d.data_type = "frame";
  d.time_ns = TimestampNs{ns, true};
  d.frame.time_ns = d.time_ns;
  d.frame.time = static_cast<long int>(ns / 1000000LL);
  d.time = d.frame.time;
  d.frame.image = cv::Mat::zeros(8, 8, CV_8UC1);
  d.frame.range = 1.0;
  return d;
}

void step(EKF & ekf, DATA d)
{
  ekf.ekf_step(d);
}

KEYFRAME sample_kf(int64_t source_ns)
{
  KEYFRAME kf;
  kf.r_N = {1.0, 2.0, 3.0};
  kf.source_time_ms = static_cast<long int>(source_ns / 1000000LL);
  kf.source_stamp_valid = true;
  kf.keyframe_id = 7;
  kf.stream = 0;
  kf.frame = cv::Mat::zeros(8, 8, CV_8UC1);
  return kf;
}

}  // namespace

TEST(VisualPublicationD2a, LastCorrectionIsFrame)
{
  const auto p = localslam::plan_post_cycle_publications(
    true, true, true, false, false);
  EXPECT_TRUE(p.regular_state);
  EXPECT_TRUE(p.visual_map);
  EXPECT_FALSE(p.keyframe);
}

TEST(VisualPublicationD2a, FrameThenNonvisualDoesNotSuppressVisual)
{
  const auto p = localslam::plan_post_cycle_publications(
    true, true, true, true, false);
  EXPECT_TRUE(p.visual_map);
  EXPECT_TRUE(p.keyframe);
}

TEST(VisualPublicationD2a, NonvisualOnlyNoVisualOutputs)
{
  const auto p = localslam::plan_post_cycle_publications(
    true, true, false, false, false);
  EXPECT_TRUE(p.regular_state);
  EXPECT_FALSE(p.visual_map);
  EXPECT_FALSE(p.keyframe);
}

TEST(VisualPublicationD2a, FrameWithoutVisualUpdate)
{
  parameters par = make_par(false);
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  step(ekf, frame_at(40'000'000LL));
  EXPECT_FALSE(ekf.visual_update_executed());
  const auto p = localslam::plan_post_cycle_publications(
    true, true, ekf.visual_update_executed(), ekf.keyframe_pending(),
    ekf.keyframe_cl_pending());
  EXPECT_FALSE(p.visual_map);
  EXPECT_FALSE(p.keyframe);
}

TEST(VisualPublicationD2a, VisualUpdateWithoutKeyframe)
{
  parameters par = make_par(true);
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  step(ekf, frame_at(40'000'000LL));
  EXPECT_TRUE(ekf.visual_update_executed());
  EXPECT_FALSE(ekf.keyframe_pending());
  const auto p = localslam::plan_post_cycle_publications(
    true, true, ekf.visual_update_executed(), ekf.keyframe_pending(),
    ekf.keyframe_cl_pending());
  EXPECT_TRUE(p.visual_map);
  EXPECT_FALSE(p.keyframe);
}

TEST(VisualPublicationD2a, KeyframeSurvivesLaterModality)
{
  parameters par = make_par(true);
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  const KEYFRAME armed = sample_kf(40'000'000LL);
  ekf.test_arm_pending_keyframe(armed);
  step(ekf, frame_at(40'000'000LL));
  step(ekf, att(50'000'000LL));
  EXPECT_TRUE(ekf.visual_update_executed());
  EXPECT_TRUE(ekf.keyframe_pending());
  KEYFRAME got;
  ASSERT_TRUE(ekf.get_KeyFrame(got));
  EXPECT_EQ(got.keyframe_id, armed.keyframe_id);
  EXPECT_EQ(got.source_time_ms, armed.source_time_ms);
  EXPECT_NEAR(got.r_N(0), 1.0, 1e-12);
  EXPECT_NEAR(got.r_N(1), 2.0, 1e-12);
  EXPECT_NEAR(got.r_N(2), 3.0, 1e-12);
  EXPECT_FALSE(ekf.get_KeyFrame(got));
}

TEST(VisualPublicationD2a, OdometryThrottleDoesNotDropKeyframeOrVisual)
{
  const auto p = localslam::plan_post_cycle_publications(
    true, false, true, true, false);
  EXPECT_FALSE(p.regular_state);
  EXPECT_TRUE(p.visual_map);
  EXPECT_TRUE(p.keyframe);
}

TEST(VisualPublicationD2a, NoDuplicateVisualOrKeyframe)
{
  parameters par = make_par(true);
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  step(ekf, frame_at(40'000'000LL));
  ekf.test_arm_pending_keyframe(sample_kf(40'000'000LL));
  EXPECT_TRUE(ekf.consume_visual_update_executed());
  EXPECT_FALSE(ekf.consume_visual_update_executed());
  KEYFRAME kf;
  EXPECT_TRUE(ekf.get_KeyFrame(kf));
  EXPECT_FALSE(ekf.get_KeyFrame(kf));
}

TEST(VisualPublicationD2a, ResetClearsPendingVisualAndKeyframe)
{
  parameters par = make_par(true);
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  step(ekf, frame_at(40'000'000LL));
  ekf.test_arm_pending_keyframe(sample_kf(40'000'000LL));
  ASSERT_TRUE(ekf.visual_update_executed());
  ASSERT_TRUE(ekf.keyframe_pending());
  ekf.set_ekf_initialized_statet(false);
  EXPECT_FALSE(ekf.visual_update_executed());
  EXPECT_FALSE(ekf.keyframe_pending());
}

TEST(VisualPublicationD2a, KeyframeSnapshotNotRewrittenByLaterState)
{
  parameters par = make_par(false);
  EKF ekf(par);
  DATA init = att(0);
  ekf.system_init(init);
  ekf.latch_authoritative_state_time_after_init(init);
  KEYFRAME armed = sample_kf(20'000'000LL);
  armed.r_N = {9.0, 8.0, 7.0};
  ekf.test_arm_pending_keyframe(armed);
  step(ekf, att(40'000'000LL));
  arma::vec::fixed<13> x;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x, P);
  KEYFRAME got;
  ASSERT_TRUE(ekf.get_KeyFrame(got));
  EXPECT_NEAR(got.r_N(0), 9.0, 1e-12);
  EXPECT_NEAR(got.r_N(1), 8.0, 1e-12);
  EXPECT_NEAR(got.r_N(2), 7.0, 1e-12);
  EXPECT_NE(x(7), 9.0);
  EXPECT_EQ(got.source_time_ms, 20);
}

TEST(VisualPublicationD2a, IncompleteCyclePublishesNothing)
{
  const auto p = localslam::plan_post_cycle_publications(
    false, true, true, true, true);
  EXPECT_FALSE(p.regular_state);
  EXPECT_FALSE(p.visual_map);
  EXPECT_FALSE(p.keyframe);
  EXPECT_FALSE(p.keyframe_cl);
}
