/**
 * NAM-A3.1b Gate A — nam_visual frames and grayscale conversion.
 */

#include <gtest/gtest.h>
#include <opencv2/core.hpp>

#include "camera_model.hpp"
#include "visual/camera_frame.hpp"
#include "visual/image_conversion.hpp"

using nam::make_default_slam_payload_camera_model;
using nam::visual::BoundedFrameStore;
using nam::visual::CameraFrame;
using nam::visual::FrameValidationStatus;
using nam::visual::ImageConversionStatus;
using nam::visual::convert_to_grayscale_8u;
using nam::visual::encoding_supported;
using nam::visual::validate_camera_frame;

TEST(NamA31bGateA, EncodingSupportMatrix)
{
  EXPECT_TRUE(encoding_supported("mono8"));
  EXPECT_TRUE(encoding_supported("rgb8"));
  EXPECT_TRUE(encoding_supported("bgr8"));
  EXPECT_TRUE(encoding_supported("rgba8"));
  EXPECT_TRUE(encoding_supported("bgra8"));
  EXPECT_FALSE(encoding_supported("bayer_rggb8"));
  EXPECT_FALSE(encoding_supported("mono16"));
}

TEST(NamA31bGateA, GrayscaleConversionRgbVsBgr)
{
  cv::Mat bgr(2, 2, CV_8UC3);
  bgr.setTo(cv::Scalar(10, 20, 200));  // B,G,R
  cv::Mat rgb(2, 2, CV_8UC3);
  rgb.setTo(cv::Scalar(200, 20, 10));  // R,G,B same physical color as above
  auto cb = convert_to_grayscale_8u(bgr, "bgr8");
  auto cr = convert_to_grayscale_8u(rgb, "rgb8");
  ASSERT_EQ(cb.status, ImageConversionStatus::Ok);
  ASSERT_EQ(cr.status, ImageConversionStatus::Ok);
  EXPECT_EQ(cv::norm(cb.gray, cr.gray, cv::NORM_INF), 0.0);

  auto bad = convert_to_grayscale_8u(bgr, "rgb8");  // wrong channel order interpretation
  // Still converts (same channel count) but values differ from correct bgr path.
  ASSERT_EQ(bad.status, ImageConversionStatus::Ok);
  EXPECT_GT(cv::norm(bad.gray, cb.gray, cv::NORM_INF), 0.0);
}

TEST(NamA31bGateA, Mono8SharesStorageUntilClone)
{
  cv::Mat mono(4, 4, CV_8UC1, cv::Scalar(42));
  auto c = convert_to_grayscale_8u(mono, "mono8");
  ASSERT_EQ(c.status, ImageConversionStatus::Ok);
  EXPECT_FALSE(c.allocated);
  EXPECT_EQ(c.gray.data, mono.data);
}

TEST(NamA31bGateA, BoundedStoreOwnershipAndOverwrite)
{
  auto cal = make_default_slam_payload_camera_model();
  BoundedFrameStore store;
  CameraFrame f;
  f.acquisition_stamp = 1000;
  f.calibration_generation = cal.generation;
  f.optical_frame = cal.optical_frame;
  f.gray = cv::Mat(cal.intrinsics.height, cal.intrinsics.width, CV_8UC1, cv::Scalar(1));
  ASSERT_TRUE(store.admit(f, cal));
  const uchar * p0 = store.latest()->gray.data;
  f.gray.setTo(99);  // mutate caller buffer
  EXPECT_EQ(store.latest()->gray.at<uchar>(0, 0), 1);  // retained clone
  EXPECT_NE(store.latest()->gray.data, f.gray.data);

  f.acquisition_stamp = 2000;
  f.gray = cv::Mat(cal.intrinsics.height, cal.intrinsics.width, CV_8UC1, cv::Scalar(2));
  ASSERT_TRUE(store.admit(f, cal));
  EXPECT_EQ(store.size(), 2u);
  EXPECT_EQ(store.latest()->gray.at<uchar>(0, 0), 2);
  EXPECT_EQ(store.previous()->gray.at<uchar>(0, 0), 1);

  f.acquisition_stamp = 3000;
  f.gray = cv::Mat(cal.intrinsics.height, cal.intrinsics.width, CV_8UC1, cv::Scalar(3));
  ASSERT_TRUE(store.admit(f, cal));
  EXPECT_EQ(store.overwrite_count(), 1u);
  EXPECT_EQ(store.latest()->gray.at<uchar>(0, 0), 3);
  (void)p0;
}

TEST(NamA31bGateA, RejectInvalidFramePreservesStore)
{
  auto cal = make_default_slam_payload_camera_model();
  BoundedFrameStore store;
  CameraFrame ok;
  ok.acquisition_stamp = 1;
  ok.calibration_generation = cal.generation;
  ok.optical_frame = cal.optical_frame;
  ok.gray = cv::Mat(cal.intrinsics.height, cal.intrinsics.width, CV_8UC1);
  ASSERT_TRUE(store.admit(ok, cal));

  CameraFrame bad = ok;
  bad.gray = cv::Mat();  // empty
  EXPECT_FALSE(store.admit(bad, cal));
  EXPECT_EQ(store.size(), 1u);
  EXPECT_EQ(validate_camera_frame(bad, &cal), FrameValidationStatus::Empty);
}
