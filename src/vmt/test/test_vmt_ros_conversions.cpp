// VMT-IMPL-A7a adapter tests A–H, N (partial).

#include "ros/split_position_matcher.hpp"
#include "ros/vmt_ros_conversions.hpp"

#include <gtest/gtest.h>
#include <sensor_msgs/image_encodings.hpp>

#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace
{

using vmt::CameraCalibration;
using vmt::CameraExtrinsics;
using vmt::DistortionModel;
using vmt::EmptyFramePolicy;
using vmt::Quatd;
using vmt::RosAdapterFrameConfig;
using vmt::RosConversionStatus;
using vmt::SplitMatchStatus;
using vmt::SplitPositionMatcher;
using vmt::Timestamp;
using vmt::TimestampedAttitude;
using vmt::TimestampedPosition;
using vmt::Vec3d;

RosAdapterFrameConfig frames()
{
  RosAdapterFrameConfig f;
  f.expected_body_frame = "payload_ahrs";
  f.expected_map_frame = "odom";
  f.expected_optical_frame = "payload_camera_optical";
  f.empty_frame_policy = EmptyFramePolicy::Allow;
  return f;
}

builtin_interfaces::msg::Time make_time(std::int64_t ns)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<std::int32_t>(ns / 1000000000LL);
  t.nanosec = static_cast<std::uint32_t>(ns % 1000000000LL);
  return t;
}

sensor_msgs::msg::Imu make_imu(
  std::int64_t ns, double x, double y, double z, double w,
  const std::string & frame = "payload_ahrs")
{
  sensor_msgs::msg::Imu m;
  m.header.stamp = make_time(ns);
  m.header.frame_id = frame;
  m.orientation.x = x;
  m.orientation.y = y;
  m.orientation.z = z;
  m.orientation.w = w;
  m.orientation_covariance[0] = 0.0;
  m.angular_velocity.x = 9.9;  // must be ignored
  m.linear_acceleration.z = 9.9;
  return m;
}

geometry_msgs::msg::PointStamped make_point(
  std::int64_t ns, double x, double y, double z,
  const std::string & frame = "odom")
{
  geometry_msgs::msg::PointStamped m;
  m.header.stamp = make_time(ns);
  m.header.frame_id = frame;
  m.point.x = x;
  m.point.y = y;
  m.point.z = z;
  return m;
}

sensor_msgs::msg::CameraInfo make_info(
  std::int64_t ns, int w = 640, int h = 480,
  const std::string & model = "plumb_bob")
{
  sensor_msgs::msg::CameraInfo m;
  m.header.stamp = make_time(ns);
  m.header.frame_id = "payload_camera_optical";
  m.width = static_cast<std::uint32_t>(w);
  m.height = static_cast<std::uint32_t>(h);
  m.distortion_model = model;
  m.d = {0, 0, 0, 0, 0};
  m.k = {500, 0, 320, 0, 500, 240, 0, 0, 1};
  m.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  m.p = {500, 0, 320, 0, 0, 500, 240, 0, 0, 0, 1, 0};
  return m;
}

sensor_msgs::msg::Image make_image(
  std::int64_t ns, int w, int h, const std::string & enc)
{
  sensor_msgs::msg::Image m;
  m.header.stamp = make_time(ns);
  m.header.frame_id = "payload_camera_optical";
  m.width = static_cast<std::uint32_t>(w);
  m.height = static_cast<std::uint32_t>(h);
  m.encoding = enc;
  m.is_bigendian = 0;
  const int channels = (enc == sensor_msgs::image_encodings::MONO8) ? 1 : 3;
  m.step = static_cast<std::uint32_t>(w * channels);
  m.data.assign(static_cast<std::size_t>(w * h * channels), 42);
  if (enc == sensor_msgs::image_encodings::RGB8 && w * h > 0) {
    m.data[0] = 255;  // R
    m.data[1] = 0;
    m.data[2] = 0;
  }
  return m;
}

}  // namespace

// A/B: orientation-only Imu, quaternion ordering, availability, frame.
TEST(VmtRosConversions, AttitudeFromImuOrientationOnly)
{
  auto imu = make_imu(1'000'000'000LL, 0.0, 0.0, 0.0, 1.0);
  TimestampedAttitude out;
  const auto r = vmt::attitude_from_imu(imu, frames(), out);
  ASSERT_TRUE(r.ok());
  EXPECT_EQ(out.stamp, 1'000'000'000LL);
  EXPECT_NEAR(out.q_MB[0], 1.0, 1e-12);
  EXPECT_NEAR(out.q_MB[1], 0.0, 1e-12);
}

TEST(VmtRosConversions, AttitudeQuaternionOrderingXyzwToWxyz)
{
  const double a = std::sqrt(0.5);
  auto imu = make_imu(2'000'000'000LL, a, -a, 0.0, 0.0);  // XYZW
  TimestampedAttitude out;
  ASSERT_TRUE(vmt::attitude_from_imu(imu, frames(), out).ok());
  EXPECT_NEAR(out.q_MB[0], 0.0, 1e-9);   // w
  EXPECT_NEAR(out.q_MB[1], a, 1e-9);     // x
  EXPECT_NEAR(out.q_MB[2], -a, 1e-9);    // y
  EXPECT_NEAR(out.q_MB[3], 0.0, 1e-9);   // z
}

TEST(VmtRosConversions, AttitudeOrientationUnavailableAndFrame)
{
  auto imu = make_imu(3'000'000'000LL, 0, 0, 0, 1);
  imu.orientation_covariance[0] = -1.0;
  TimestampedAttitude out;
  EXPECT_EQ(
    vmt::attitude_from_imu(imu, frames(), out).status,
    RosConversionStatus::OrientationUnavailable);

  imu = make_imu(3'000'000'000LL, 0, 0, 0, 1, "wrong_frame");
  auto f = frames();
  f.empty_frame_policy = EmptyFramePolicy::Reject;
  EXPECT_EQ(
    vmt::attitude_from_imu(imu, f, out).status,
    RosConversionStatus::FrameMismatch);

  imu = make_imu(3'000'000'000LL, 0, 0, 0, 0);  // zero quat
  EXPECT_EQ(
    vmt::attitude_from_imu(imu, frames(), out).status,
    RosConversionStatus::InvalidQuaternion);
}

// C: complete XYZ
TEST(VmtRosConversions, CompleteXyzPosition)
{
  auto pt = make_point(5'000'000'000LL, 1.5, -2.0, 10.25);
  TimestampedPosition out;
  ASSERT_TRUE(vmt::position_xyz_from_point(pt, frames(), out).ok());
  EXPECT_EQ(out.stamp, 5'000'000'000LL);
  EXPECT_DOUBLE_EQ(out.p_M[0], 1.5);
  EXPECT_DOUBLE_EQ(out.p_M[1], -2.0);
  EXPECT_DOUBLE_EQ(out.p_M[2], 10.25);
}

// D/E: split XY/Z + reference origin
TEST(VmtRosConversions, SplitXyZExactStampMatch)
{
  SplitPositionMatcher matcher;
  auto a = matcher.push_xy(100, 3.0, 4.0);
  EXPECT_EQ(a.status, SplitMatchStatus::Pending);
  auto b = matcher.push_altitude(100, 12.0);
  ASSERT_EQ(b.status, SplitMatchStatus::Matched);
  EXPECT_DOUBLE_EQ(b.position.p_M[0], 3.0);
  EXPECT_DOUBLE_EQ(b.position.p_M[1], 4.0);
  EXPECT_DOUBLE_EQ(b.position.p_M[2], 12.0);
  EXPECT_EQ(b.position.stamp, 100);
}

TEST(VmtRosConversions, SplitXyZRejectsUnrelatedLatest)
{
  SplitPositionMatcher matcher;
  matcher.push_xy(100, 1.0, 2.0);
  auto late = matcher.push_altitude(200, 9.0);  // different stamp
  EXPECT_EQ(late.status, SplitMatchStatus::Pending);
  EXPECT_EQ(matcher.pending_xy(), 1u);
  EXPECT_EQ(matcher.pending_alt(), 1u);
}

TEST(VmtRosConversions, ReferenceOriginConsistentEnuNoSilentOffset)
{
  // Verified policy: absolute Z + XY in same odom ENU — offset 0.
  auto xy = make_point(50, 1.0, 2.0, 0.0);
  auto alt = make_point(50, 0.0, 0.0, 15.5);
  Timestamp sx = 0, sa = 0;
  double x = 0, y = 0, z = 0;
  ASSERT_TRUE(vmt::position_xy_from_point(xy, frames(), sx, x, y).ok());
  ASSERT_TRUE(vmt::altitude_from_point(alt, frames(), sa, z).ok());
  EXPECT_EQ(sx, sa);
  SplitPositionMatcher matcher;  // offset 0
  matcher.push_xy(sx, x, y);
  auto m = matcher.push_altitude(sa, z);
  ASSERT_EQ(m.status, SplitMatchStatus::Matched);
  EXPECT_DOUBLE_EQ(m.position.p_M[2], 15.5);

  TimestampedPosition with_offset;
  ASSERT_TRUE(
    vmt::position_xyz_from_point(alt, frames(), with_offset, 1.0).ok());
  EXPECT_DOUBLE_EQ(with_offset.p_M[2], 14.5);  // explicit offset only
}

// F: image encodings
TEST(VmtRosConversions, ImageEncodingsMonoBgrRgb)
{
  cv::Mat img;
  Timestamp stamp = 0;

  auto mono = make_image(10, 4, 3, sensor_msgs::image_encodings::MONO8);
  ASSERT_TRUE(vmt::image_from_msg(mono, frames(), img, stamp).ok());
  EXPECT_EQ(img.type(), CV_8UC1);
  EXPECT_EQ(stamp, 10);

  auto bgr = make_image(11, 4, 3, sensor_msgs::image_encodings::BGR8);
  ASSERT_TRUE(vmt::image_from_msg(bgr, frames(), img, stamp).ok());
  EXPECT_EQ(img.type(), CV_8UC3);

  auto rgb = make_image(12, 2, 1, sensor_msgs::image_encodings::RGB8);
  ASSERT_TRUE(vmt::image_from_msg(rgb, frames(), img, stamp).ok());
  EXPECT_EQ(img.type(), CV_8UC3);
  // RGB (255,0,0) → BGR (0,0,255)
  EXPECT_EQ(img.at<cv::Vec3b>(0, 0)[0], 0);
  EXPECT_EQ(img.at<cv::Vec3b>(0, 0)[2], 255);

  auto bad = make_image(13, 2, 2, "yuv422");
  EXPECT_EQ(
    vmt::image_from_msg(bad, frames(), img, stamp).status,
    RosConversionStatus::UnsupportedEncoding);
}

// G: CameraInfo
TEST(VmtRosConversions, CameraInfoPinholeAndRejectFisheye)
{
  CameraCalibration calib;
  Timestamp stamp = 0;
  auto info = make_info(20);
  ASSERT_TRUE(vmt::camera_info_from_msg(info, frames(), calib, stamp).ok());
  EXPECT_EQ(calib.image_width, 640);
  EXPECT_DOUBLE_EQ(calib.K(0, 0), 500.0);
  EXPECT_EQ(calib.distortion_model, DistortionModel::None);

  info = make_info(21, 640, 480, "equidistant");
  EXPECT_EQ(
    vmt::camera_info_from_msg(info, frames(), calib, stamp).status,
    RosConversionStatus::UnsupportedDistortion);

  info = make_info(22, 640, 480, "fisheye");
  EXPECT_EQ(
    vmt::camera_info_from_msg(info, frames(), calib, stamp).status,
    RosConversionStatus::UnsupportedDistortion);
}

// H: extrinsics direction
TEST(VmtRosConversions, ExtrinsicsFromTransformOpticalToBody)
{
  geometry_msgs::msg::Transform tf;
  tf.translation.x = 0.1;
  tf.translation.y = 0.0;
  tf.translation.z = 0.0;
  const double a = std::sqrt(0.5);
  tf.rotation.x = a;
  tf.rotation.y = -a;
  tf.rotation.z = 0.0;
  tf.rotation.w = 0.0;
  CameraExtrinsics ext;
  ASSERT_TRUE(vmt::extrinsics_from_transform(tf, ext).ok());
  EXPECT_NEAR(ext.p_BC[0], 0.1, 1e-12);
  EXPECT_NEAR(ext.q_BC[0], 0.0, 1e-9);
  EXPECT_NEAR(ext.q_BC[1], a, 1e-9);
  EXPECT_NEAR(ext.q_BC[2], -a, 1e-9);
}

TEST(VmtRosConversions, InvalidNavInputsRejected)
{
  auto imu = make_imu(1, std::nan(""), 0, 0, 1);
  TimestampedAttitude a;
  EXPECT_EQ(
    vmt::attitude_from_imu(imu, frames(), a).status,
    RosConversionStatus::InvalidQuaternion);

  auto pt = make_point(1, std::numeric_limits<double>::infinity(), 0, 0);
  TimestampedPosition p;
  EXPECT_EQ(
    vmt::position_xyz_from_point(pt, frames(), p).status,
    RosConversionStatus::NonFinite);
}
