/**
 * Shared ORB1000 production + F0 fallback tests (I4-CLOSE).
 */

#include <algorithm>
#include <cstdlib>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/opencv.hpp>

#include "ekf.hpp"
#include "ekf_visual_shared_orb.hpp"
#include "parameters.hpp"

namespace
{

parameters make_par()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Images_number_candidate_points_detected = 50;
  par.Images_half_patch_size_when_initialized = 20;
  par.Images_minimun_distance_new_points = 10;
  par.Mono_cam_img_cols = 400;
  par.Mono_cam_img_rows = 240;
  par.Visual_init_feats_method = "undelayed_range";
  return par;
}

cv::Mat make_textured(int w = 400, int h = 240)
{
  cv::Mat img(h, w, CV_8UC1);
  cv::randu(img, 0, 255);
  for (int y = 20; y < h - 20; y += 17) {
    for (int x = 20; x < w - 20; x += 19) {
      cv::circle(img, {x, y}, 3, cv::Scalar(255), -1);
    }
  }
  return img;
}

}  // namespace

TEST(SharedOrbClose, EnvDefaultOrb1000)
{
  unsetenv("LSLAM_SHARED_ORB");
  EXPECT_EQ(localslam::shared_orb_mode_from_env(), localslam::SharedOrbMode::Orb1000);
}

TEST(SharedOrbClose, EnvExplicitOrb1000)
{
  setenv("LSLAM_SHARED_ORB", "orb1000", 1);
  EXPECT_EQ(localslam::shared_orb_mode_from_env(), localslam::SharedOrbMode::Orb1000);
  unsetenv("LSLAM_SHARED_ORB");
}

TEST(SharedOrbClose, EnvF0Fallback)
{
  setenv("LSLAM_SHARED_ORB", "f0", 1);
  EXPECT_EQ(localslam::shared_orb_mode_from_env(), localslam::SharedOrbMode::Off);
  unsetenv("LSLAM_SHARED_ORB");
}

TEST(SharedOrbClose, EnvRetiredF1Throws)
{
  setenv("LSLAM_SHARED_ORB", "f1", 1);
  EXPECT_THROW(localslam::shared_orb_mode_from_env(), std::invalid_argument);
  unsetenv("LSLAM_SHARED_ORB");
}

TEST(SharedOrbClose, EnvInvalidThrows)
{
  setenv("LSLAM_SHARED_ORB", "f2", 1);
  EXPECT_THROW(localslam::shared_orb_mode_from_env(), std::invalid_argument);
  unsetenv("LSLAM_SHARED_ORB");
}

TEST(SharedOrbClose, DefaultEkfModeOrb1000)
{
  unsetenv("LSLAM_SHARED_ORB");
  parameters par = make_par();
  EKF ekf(par);
  EXPECT_EQ(ekf.test_shared_orb_mode(), localslam::SharedOrbMode::Orb1000);
}

TEST(SharedOrbClose, PoolMatchesIndependentOrb1000)
{
  unsetenv("LSLAM_SHARED_ORB");
  cv::Mat img = make_textured();
  std::vector<cv::KeyPoint> ref_kps;
  cv::Mat ref_desc;
  cv::ORB::create(1000, 1.2f, 8, 16, 0, 2, cv::ORB::FAST_SCORE, 31, 5)
    ->detectAndCompute(img, cv::Mat(), ref_kps, ref_desc);
  ASSERT_FALSE(ref_kps.empty());

  parameters par = make_par();
  EKF ekf(par);
  ekf.test_set_shared_orb_mode(localslam::SharedOrbMode::Orb1000);
  FRAME frame;
  frame.image = img;
  ekf.test_begin_visual_frame_orb_pool(&frame);
  ekf.test_ensure_shared_orb_pool(&frame, true);
  ASSERT_TRUE(ekf.test_frame_orb_pool().valid);
  EXPECT_EQ(ekf.test_frame_orb_pool().nfeatures_requested, 1000);
  ASSERT_EQ(ekf.test_frame_orb_pool().keypoints.size(), ref_kps.size());
  EXPECT_EQ(
    cv::norm(ekf.test_frame_orb_pool().descriptors, ref_desc, cv::NORM_HAMMING),
    0.0);
}

TEST(SharedOrbClose, InitDoesNotMutateMatchingPoolOrder)
{
  unsetenv("LSLAM_SHARED_ORB");
  parameters par = make_par();
  EKF ekf(par);
  ekf.test_set_shared_orb_mode(localslam::SharedOrbMode::Orb1000);
  FRAME frame;
  frame.image = make_textured();
  ekf.test_begin_visual_frame_orb_pool(&frame);
  ekf.test_ensure_shared_orb_pool(&frame, true);
  ASSERT_TRUE(ekf.test_frame_orb_pool().valid);
  std::vector<cv::KeyPoint> before = ekf.test_frame_orb_pool().keypoints;
  cv::Mat before_desc = ekf.test_frame_orb_pool().descriptors.clone();

  std::vector<cv::KeyPoint> pts;
  cv::Mat desc;
  ekf.test_select_init_from_shared_pool(&frame, pts, desc);

  ASSERT_EQ(ekf.test_frame_orb_pool().keypoints.size(), before.size());
  for (size_t i = 0; i < before.size(); ++i) {
    EXPECT_EQ(ekf.test_frame_orb_pool().keypoints[i].pt, before[i].pt);
  }
  EXPECT_EQ(
    cv::norm(ekf.test_frame_orb_pool().descriptors, before_desc, cv::NORM_HAMMING),
    0.0);
}

TEST(SharedOrbClose, FramePoolLifecycleNoStale)
{
  unsetenv("LSLAM_SHARED_ORB");
  parameters par = make_par();
  EKF ekf(par);
  ekf.test_set_shared_orb_mode(localslam::SharedOrbMode::Orb1000);

  FRAME fa;
  fa.image = make_textured(400, 240);
  FRAME fb;
  fb.image = make_textured(400, 240);
  cv::randu(fb.image, 0, 255);

  ekf.test_begin_visual_frame_orb_pool(&fa);
  ekf.test_ensure_shared_orb_pool(&fa, true);
  ASSERT_TRUE(ekf.test_frame_orb_pool().valid);
  const uint64_t seq1 = ekf.test_frame_orb_pool().image_seq;
  cv::Mat desc1 = ekf.test_frame_orb_pool().descriptors.clone();

  ekf.test_begin_visual_frame_orb_pool(&fb);
  EXPECT_FALSE(ekf.test_frame_orb_pool().valid);
  EXPECT_NE(ekf.test_frame_orb_pool().image_seq, seq1);

  ekf.test_ensure_shared_orb_pool(&fb, true);
  ASSERT_TRUE(ekf.test_frame_orb_pool().valid);
  EXPECT_EQ(ekf.test_frame_orb_pool().image_seq, seq1 + 1);
  if (!desc1.empty() && !ekf.test_frame_orb_pool().descriptors.empty() &&
      desc1.rows == ekf.test_frame_orb_pool().descriptors.rows) {
    EXPECT_NE(
      cv::norm(desc1, ekf.test_frame_orb_pool().descriptors, cv::NORM_HAMMING), 0.0);
  }
}

TEST(SharedOrbClose, F0ModeDoesNotFillSharedPoolByDefault)
{
  unsetenv("LSLAM_SHARED_ORB");
  parameters par = make_par();
  EKF ekf(par);
  ekf.test_set_shared_orb_mode(localslam::SharedOrbMode::Off);
  EXPECT_EQ(ekf.test_shared_orb_mode(), localslam::SharedOrbMode::Off);
  EXPECT_FALSE(ekf.test_frame_orb_pool().valid);
}
