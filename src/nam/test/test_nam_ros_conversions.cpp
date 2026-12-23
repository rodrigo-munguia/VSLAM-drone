/**
 * NAM-A2a.6c: pure ROS message → NAM measurement conversions.
 */

#include <cmath>
#include <iostream>
#include <limits>

#include <gtest/gtest.h>

#include "ahrs_compatibility.hpp"
#include "nam_config.hpp"
#include "nam_ros_conversions.hpp"
#include "quaternion_math.hpp"
#include "timestamp.hpp"

using nam::ConversionStatus;
using nam::CovariancePolicy;
using nam::EmptyFramePolicy;
using nam::NamConfig;
using nam::NamRosAdapterConfig;

namespace
{

NamRosAdapterConfig adapter()
{
  NamRosAdapterConfig a = NamRosAdapterConfig::ShippedDefaults();
  a.world_frame_id = "odom";
  a.body_frame_id = "base_link";
  return a;
}

builtin_interfaces::msg::Time ros_time(int32_t sec, uint32_t nsec)
{
  builtin_interfaces::msg::Time t;
  t.sec = sec;
  t.nanosec = nsec;
  return t;
}

sensor_msgs::msg::Imu make_imu(double x, double y, double z, double w)
{
  sensor_msgs::msg::Imu m;
  m.header.stamp = ros_time(10, 500000000u);
  m.header.frame_id = "base_link";
  m.orientation.x = x;
  m.orientation.y = y;
  m.orientation.z = z;
  m.orientation.w = w;
  m.orientation_covariance[0] = 0.0;  // available
  return m;
}

geometry_msgs::msg::PointStamped make_point(double x, double y, double z)
{
  geometry_msgs::msg::PointStamped m;
  m.header.stamp = ros_time(3, 250u);
  m.header.frame_id = "odom";
  m.point.x = x;
  m.point.y = y;
  m.point.z = z;
  return m;
}

}  // namespace

// --- Stamps ------------------------------------------------------------------

TEST(NamRosConversions, StampIntegerNanoseconds)
{
  const auto s = nam::stamp_from_ros(ros_time(12, 345678901u));
  ASSERT_TRUE(s.has_value());
  EXPECT_EQ(*s, 12345678901LL);
  const auto z = nam::stamp_from_ros(ros_time(0, 0));
  ASSERT_TRUE(z.has_value());  // zero is valid
  EXPECT_EQ(*z, 0);
}

TEST(NamRosConversions, StampRoundTrip)
{
  const int32_t secs[] = {0, 1, 5, 1700000000, 2147483647, -1, -100};
  const uint32_t nsecs[] = {0u, 1u, 999999999u, 123456789u};
  int n = 0;
  for (auto sec : secs) {
    for (auto ns : nsecs) {
      const auto t = nam::stamp_from_ros(ros_time(sec, ns));
      ASSERT_TRUE(t.has_value()) << sec << "." << ns;
      const auto back = nam::stamp_to_ros(*t);
      ASSERT_TRUE(back.has_value());
      EXPECT_EQ(back->sec, sec);
      EXPECT_EQ(back->nanosec, ns);
      ++n;
    }
  }
  std::cout << "NAM_A2A6C_STAMP_ROUNDTRIP_CASES=" << n << std::endl;
}

TEST(NamRosConversions, StampDomainAndInvalid)
{
  // nanosec out of range.
  EXPECT_FALSE(nam::stamp_from_ros(ros_time(1, 1000000000u)).has_value());
  EXPECT_FALSE(nam::stamp_from_ros(ros_time(1, 4294967295u)).has_value());
  // stamp_to_ros rejects out-of-domain timestamps.
  EXPECT_FALSE(nam::stamp_to_ros(nam::kTimestampMax + 1).has_value());
  EXPECT_FALSE(nam::stamp_to_ros(nam::kTimestampMin - 1).has_value());
  // In domain but seconds overflow int32.
  EXPECT_FALSE(nam::stamp_to_ros(nam::kTimestampMax).has_value());
}

// --- Frames ------------------------------------------------------------------

TEST(NamRosConversions, FrameMatchingPolicy)
{
  EXPECT_TRUE(nam::frame_matches("odom", "odom", EmptyFramePolicy::AllowEmpty));
  EXPECT_TRUE(nam::frame_matches("", "odom", EmptyFramePolicy::AllowEmpty));
  EXPECT_FALSE(nam::frame_matches("", "odom", EmptyFramePolicy::RejectEmpty));
  EXPECT_FALSE(nam::frame_matches("map", "odom", EmptyFramePolicy::AllowEmpty));
  EXPECT_FALSE(nam::frame_matches("Odom", "odom", EmptyFramePolicy::AllowEmpty));
}

TEST(NamRosConversions, FrameChecksPerSensor)
{
  const NamConfig cfg = NamConfig::ShippedDefaults();
  NamRosAdapterConfig a = adapter();

  nam::TimestampedAttitude att;
  auto imu = make_imu(0, 0, 0, 1);
  imu.header.frame_id = "wrong";
  EXPECT_EQ(nam::attitude_from_imu(imu, cfg, a, att).status,
    ConversionStatus::FrameMismatch);
  imu.header.frame_id = "";
  EXPECT_TRUE(nam::attitude_from_imu(imu, cfg, a, att).ok());
  a.empty_frame_policy = EmptyFramePolicy::RejectEmpty;
  EXPECT_EQ(nam::attitude_from_imu(imu, cfg, a, att).status,
    ConversionStatus::FrameMismatch);
  a.empty_frame_policy = EmptyFramePolicy::AllowEmpty;

  nam::TimestampedPositionXy xy;
  auto pt = make_point(1, 2, 3);
  pt.header.frame_id = "map";  // world is odom
  EXPECT_EQ(nam::position_xy_from_point(pt, cfg, a, xy).status,
    ConversionStatus::FrameMismatch);
  a.world_frame_id = "map";
  EXPECT_TRUE(nam::position_xy_from_point(pt, cfg, a, xy).ok());
  a.world_frame_id = "odom";

  geometry_msgs::msg::TwistWithCovarianceStamped tw;
  tw.header.stamp = ros_time(1, 0);
  tw.header.frame_id = "base_link";  // body-frame velocity is NOT accepted
  nam::TimestampedVelocityWorld vel;
  EXPECT_EQ(nam::velocity_world_from_twist(tw, cfg, a, vel).status,
    ConversionStatus::FrameMismatch);
  tw.header.frame_id = "odom";
  EXPECT_TRUE(nam::velocity_world_from_twist(tw, cfg, a, vel).ok());
}

// --- Attitude ----------------------------------------------------------------

TEST(NamRosConversions, AttitudeQuaternionXyzwToWxyz)
{
  const NamConfig cfg = NamConfig::ShippedDefaults();
  // Non-trivial rotation, deliberately unnormalized (scale 2).
  arma::vec::fixed<4> q_ref;
  ASSERT_TRUE(nam::quaternion_from_ros_rpy(0.3, -0.2, 1.1, q_ref));
  // q_ref is WXYZ; build ROS XYZW from it.
  auto imu = make_imu(2.0 * q_ref(1), 2.0 * q_ref(2), 2.0 * q_ref(3), 2.0 * q_ref(0));
  nam::TimestampedAttitude att;
  const auto r = nam::attitude_from_imu(imu, cfg, adapter(), att);
  ASSERT_TRUE(r.ok());
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(att.q_WB(i), q_ref(i), 1e-14);
  }
  EXPECT_NEAR(arma::norm(att.q_WB), 1.0, 1e-14);
  EXPECT_EQ(att.stamp, 10500000000LL);
  EXPECT_EQ(att.identity.source_id, nam::kSourceAttitude);
  EXPECT_EQ(att.identity.observation_id, 10500000000ULL);
  ASSERT_TRUE(att.R_theta.has_value());
  EXPECT_DOUBLE_EQ((*att.R_theta)(0, 0), 0.05 * 0.05);
  EXPECT_DOUBLE_EQ((*att.R_theta)(2, 2), 0.05 * 0.05);
  EXPECT_DOUBLE_EQ((*att.R_theta)(0, 1), 0.0);

  // Pure yaw 90 deg: ROS (0,0,sin45,cos45) → WXYZ (cos45,0,0,sin45).
  const double h = std::sqrt(0.5);
  auto yaw = make_imu(0, 0, h, h);
  ASSERT_TRUE(nam::attitude_from_imu(yaw, cfg, adapter(), att).ok());
  EXPECT_NEAR(att.q_WB(0), h, 1e-15);
  EXPECT_NEAR(att.q_WB(3), h, 1e-15);
  EXPECT_NEAR(att.q_WB(1), 0.0, 1e-15);
}

TEST(NamRosConversions, ImuOrientationUnavailableSentinel)
{
  const NamConfig cfg = NamConfig::ShippedDefaults();
  auto imu = make_imu(0, 0, 0, 1);
  imu.orientation_covariance[0] = -1.0;
  nam::TimestampedAttitude att;
  EXPECT_EQ(nam::attitude_from_imu(imu, cfg, adapter(), att).status,
    ConversionStatus::OrientationUnavailable);
  // -1 elsewhere is not the sentinel.
  imu.orientation_covariance[0] = 0.0;
  imu.orientation_covariance[4] = -1.0;
  EXPECT_TRUE(nam::attitude_from_imu(imu, cfg, adapter(), att).ok());
}

TEST(NamRosConversions, AttitudeRejectsBadQuaternionAndStamp)
{
  const NamConfig cfg = NamConfig::ShippedDefaults();
  nam::TimestampedAttitude att;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(nam::attitude_from_imu(make_imu(0, 0, 0, 0), cfg, adapter(), att).status,
    ConversionStatus::InvalidQuaternion);
  EXPECT_EQ(nam::attitude_from_imu(make_imu(nan, 0, 0, 1), cfg, adapter(), att).status,
    ConversionStatus::NonFinite);
  auto imu = make_imu(0, 0, 0, 1);
  imu.header.stamp.nanosec = 2000000000u;
  EXPECT_EQ(nam::attitude_from_imu(imu, cfg, adapter(), att).status,
    ConversionStatus::InvalidStamp);
}

TEST(NamRosConversions, AttitudeMessageCovariancePolicy)
{
  const NamConfig cfg = NamConfig::ShippedDefaults();
  NamRosAdapterConfig a = adapter();
  auto imu = make_imu(0, 0, 0, 1);  // identity → local axes = RPY axes
  imu.orientation_covariance = {0.04, 0, 0, 0, 0.09, 0, 0, 0, 0.16};
  nam::TimestampedAttitude att;

  // Configured (default): message covariance ignored.
  auto r = nam::attitude_from_imu(imu, cfg, a, att);
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(r.message_covariance_used);
  EXPECT_DOUBLE_EQ((*att.R_theta)(1, 1), 0.05 * 0.05);

  a.covariance_policy = CovariancePolicy::Message;
  r = nam::attitude_from_imu(imu, cfg, a, att);
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.message_covariance_used);
  EXPECT_FALSE(r.message_covariance_fallback);
  EXPECT_NEAR((*att.R_theta)(0, 0), 0.04, 1e-12);
  EXPECT_NEAR((*att.R_theta)(1, 1), 0.09, 1e-12);
  EXPECT_NEAR((*att.R_theta)(2, 2), 0.16, 1e-12);

  // All-zero (unknown) covariance is invalid → configured fallback.
  imu.orientation_covariance = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  r = nam::attitude_from_imu(imu, cfg, a, att);
  ASSERT_TRUE(r.ok());
  EXPECT_FALSE(r.message_covariance_used);
  EXPECT_TRUE(r.message_covariance_fallback);
  EXPECT_DOUBLE_EQ((*att.R_theta)(0, 0), 0.05 * 0.05);

  // Asymmetric → fallback.
  imu.orientation_covariance = {0.04, 0.01, 0, 0, 0.09, 0, 0, 0, 0.16};
  r = nam::attitude_from_imu(imu, cfg, a, att);
  EXPECT_TRUE(r.message_covariance_fallback);
}

// --- Position / altitude / velocity -------------------------------------------

TEST(NamRosConversions, PositionXyIgnoresZ)
{
  NamConfig cfg = NamConfig::ShippedDefaults();
  cfg.measurements.Sigma_pos_x = 0.4;
  cfg.measurements.Sigma_pos_y = 0.6;
  nam::TimestampedPositionXy xy;
  ASSERT_TRUE(
    nam::position_xy_from_point(make_point(1.5, -2.5, 999.0), cfg, adapter(), xy).ok());
  EXPECT_DOUBLE_EQ(xy.z_xy(0), 1.5);
  EXPECT_DOUBLE_EQ(xy.z_xy(1), -2.5);
  EXPECT_DOUBLE_EQ((*xy.R_xy)(0, 0), 0.16);
  EXPECT_DOUBLE_EQ((*xy.R_xy)(1, 1), 0.36);
  EXPECT_EQ(xy.identity.source_id, nam::kSourcePositionXy);
  EXPECT_EQ(xy.stamp, 3000000250LL);
  EXPECT_EQ(xy.identity.observation_id, 3000000250ULL);
  // NaN z is irrelevant for XY.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(
    nam::position_xy_from_point(make_point(1, 2, nan), cfg, adapter(), xy).ok());
  EXPECT_EQ(
    nam::position_xy_from_point(make_point(nan, 2, 0), cfg, adapter(), xy).status,
    ConversionStatus::NonFinite);
}

TEST(NamRosConversions, PositionXyz)
{
  const NamConfig cfg = NamConfig::ShippedDefaults();
  nam::TimestampedPositionXyz p;
  ASSERT_TRUE(
    nam::position_xyz_from_point(make_point(1, 2, 3), cfg, adapter(), p).ok());
  EXPECT_DOUBLE_EQ(p.z_xyz(2), 3.0);
  EXPECT_DOUBLE_EQ((*p.R_xyz)(2, 2), 1.5 * 1.5);
  EXPECT_EQ(p.identity.source_id, nam::kSourcePositionXyz);
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_EQ(
    nam::position_xyz_from_point(make_point(1, 2, inf), cfg, adapter(), p).status,
    ConversionStatus::NonFinite);
}

TEST(NamRosConversions, AltitudeFromPointStamped)
{
  const NamConfig cfg = NamConfig::ShippedDefaults();
  nam::TimestampedAltitude alt;
  ASSERT_TRUE(
    nam::altitude_from_point(make_point(100, 200, 12.5), cfg, adapter(), alt).ok());
  EXPECT_DOUBLE_EQ(alt.altitude, 12.5);  // x,y ignored
  ASSERT_TRUE(alt.altitude_variance.has_value());
  EXPECT_DOUBLE_EQ(*alt.altitude_variance, 1.5 * 1.5);
  EXPECT_EQ(alt.identity.source_id, nam::kSourceAltitude);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(
    nam::altitude_from_point(make_point(0, 0, nan), cfg, adapter(), alt).status,
    ConversionStatus::NonFinite);
}

#ifdef NAM_HAVE_MAVROS
TEST(NamRosConversions, AltitudeFromMavrosUsesRelativeOnly)
{
  const NamConfig cfg = NamConfig::ShippedDefaults();
  mavros_msgs::msg::Altitude m;
  m.header.stamp = ros_time(7, 1);
  m.amsl = 500.0f;
  m.local = 11.0f;
  m.relative = 4.25f;
  m.terrain = 3.0f;
  m.bottom_clearance = 2.0f;  // rangefinder: must never be nav Z
  nam::TimestampedAltitude alt;
  ASSERT_TRUE(nam::altitude_from_mavros(m, cfg, adapter(), alt).ok());
  EXPECT_DOUBLE_EQ(alt.altitude, 4.25);
  EXPECT_EQ(alt.stamp, 7000000001LL);
  EXPECT_EQ(alt.identity.source_id, nam::kSourceAltitude);
  EXPECT_DOUBLE_EQ(*alt.altitude_variance, 1.5 * 1.5);

  m.relative = std::numeric_limits<float>::quiet_NaN();
  EXPECT_EQ(nam::altitude_from_mavros(m, cfg, adapter(), alt).status,
    ConversionStatus::NonFinite);
}
#endif

TEST(NamRosConversions, VelocityWorldFromTwist)
{
  NamConfig cfg = NamConfig::ShippedDefaults();
  NamRosAdapterConfig a = adapter();
  geometry_msgs::msg::TwistWithCovarianceStamped m;
  m.header.stamp = ros_time(2, 0);
  m.header.frame_id = "odom";
  m.twist.twist.linear.x = 1.0;
  m.twist.twist.linear.y = -2.0;
  m.twist.twist.linear.z = 0.5;
  m.twist.twist.angular.z = 99.0;  // unused
  nam::TimestampedVelocityWorld v;
  auto r = nam::velocity_world_from_twist(m, cfg, a, v);
  ASSERT_TRUE(r.ok());
  EXPECT_DOUBLE_EQ(v.velocity(0), 1.0);
  EXPECT_DOUBLE_EQ(v.velocity(1), -2.0);
  EXPECT_DOUBLE_EQ(v.velocity(2), 0.5);
  EXPECT_DOUBLE_EQ((*v.R_v)(0, 0), 0.25);
  EXPECT_EQ(v.identity.source_id, nam::kSourceVelocityWorld);

  // Message policy with a valid linear block.
  a.covariance_policy = CovariancePolicy::Message;
  m.twist.covariance[0] = 0.04;
  m.twist.covariance[7] = 0.09;
  m.twist.covariance[14] = 0.16;
  r = nam::velocity_world_from_twist(m, cfg, a, v);
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.message_covariance_used);
  EXPECT_DOUBLE_EQ((*v.R_v)(1, 1), 0.09);
  // Invalid (zero) block → fallback to configured.
  m.twist.covariance.fill(0.0);
  r = nam::velocity_world_from_twist(m, cfg, a, v);
  ASSERT_TRUE(r.ok());
  EXPECT_TRUE(r.message_covariance_fallback);
  EXPECT_DOUBLE_EQ((*v.R_v)(1, 1), 0.25);
}

TEST(NamRosConversions, ObservationIdentityPerSourceStamp)
{
  const auto a = nam::make_identity(nam::kSourceAttitude, 42);
  const auto b = nam::make_identity(nam::kSourcePositionXy, 42);
  const auto c = nam::make_identity(nam::kSourceAttitude, 43);
  EXPECT_NE(a, b);  // same stamp, different source
  EXPECT_NE(a, c);
  EXPECT_EQ(a, nam::make_identity(nam::kSourceAttitude, 42));
  // Source ids are distinct per modality.
  const std::uint64_t ids[] = {
    nam::kSourceAttitude, nam::kSourcePositionXy, nam::kSourceAltitude,
    nam::kSourceVelocityWorld, nam::kSourcePositionXyz};
  for (int i = 0; i < 5; ++i) {
    for (int j = i + 1; j < 5; ++j) {
      EXPECT_NE(ids[i], ids[j]);
    }
  }
}

TEST(NamRosConversions, CovarianceValidation)
{
  arma::mat::fixed<3, 3> out;
  const double ok[9] = {1, 0.1, 0, 0.1, 2, 0, 0, 0, 3};
  EXPECT_TRUE(nam::valid_covariance3(ok, out));
  EXPECT_DOUBLE_EQ(out(0, 1), out(1, 0));
  const double nonpd[9] = {1, 2, 0, 2, 1, 0, 0, 0, 1};  // eig -1
  EXPECT_FALSE(nam::valid_covariance3(nonpd, out));
  const double nan[9] = {1, 0, 0, 0, std::nan(""), 0, 0, 0, 1};
  EXPECT_FALSE(nam::valid_covariance3(nan, out));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
