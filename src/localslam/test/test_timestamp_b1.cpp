/**
 * LSLAM-TIME-B1: focused deterministic timestamp / temporal-state tests.
 * Does not change prediction or scheduling behavior.
 */

#include <cmath>
#include <limits>

#include <gtest/gtest.h>
#include <sensor_msgs/msg/imu.hpp>

#include "ekf.hpp"
#include "localslam_types.hpp"
#include "parameters.hpp"
#include "sensor_conversions.hpp"
#include "timestamp.hpp"

using ::TimestampNs;
using ::timestamp_delta_seconds;
using ::DATA;
using ::assign_acquisition_time;
using ::data_acquisition_time;

namespace
{

parameters make_test_par()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Attitude_update = true;
  par.Altitude_update = false;
  par.Speed_update = false;
  par.Visual_update = false;
  par.GPS_update = false;
  par.Rangetobase_update = false;
  par.CL_Compute_Cp_from_start = false;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "euler";
  par.Pred_dt_max = 0.05;
  par.Pred_meas_max_gap_s = 60.0;
  par.Max_freq_output = 100;
  par.Mono_cam_frame_period = 0.0333;
  par.Data_origin = "test";
  par.Robot_init_x = 0.0;
  par.Robot_init_y = 0.0;
  par.Robot_init_z = 0.0;
  par.Robot_init_roll = 0.0;
  par.Robot_init_pitch = 0.0;
  par.Robot_init_yaw = 0.0;
  par.Mono_cam_cc_u = 320.0;
  par.Mono_cam_cc_v = 240.0;
  par.Mono_cam_fc_u = 500.0;
  par.Mono_cam_fc_v = 500.0;
  par.Mono_cam_alpha_c = 0.0;
  par.Mono_cam_2_robot_pos_x = 0.0;
  par.Mono_cam_2_robot_pos_y = 0.0;
  par.Mono_cam_2_robot_pos_z = 0.0;
  par.Mono_cam_2_robot_axis_x = 0.0;
  par.Mono_cam_2_robot_axis_y = 0.0;
  par.Mono_cam_2_robot_axis_z = 0.0;
  par.Mono_cam_distortions = {0.0, 0.0, 0.0, 0.0, 0.0};
  par.Sigma_att_update = 0.001;
  par.Sigma_att_yaw_update = par.Sigma_att_update;
  par.Sigma_w = 0.1;
  par.Sigma_a = 4.0;
  par.Tau_r = 1.0;
  par.Tau_p = 1.0e17;
  par.Stats = false;
  return par;
}

}  // namespace

TEST(TimestampB1, RosToNsPreservesSubMillisecond)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 12;
  stamp.nanosec = 345678901u;
  const TimestampNs t = TimestampNs::FromRos(stamp);
  ASSERT_TRUE(t.valid);
  EXPECT_EQ(t.ns, 12LL * 1000000000LL + 345678901LL);
  EXPECT_EQ(t.to_ms(), 12345);  // truncates sub-ms (matches legacy stamp_to_ms)
  EXPECT_EQ(localslam::conversions::stamp_to_ms(stamp), 12345);
}

TEST(TimestampB1, TimestampZeroIsValid)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 0;
  stamp.nanosec = 0;
  const TimestampNs t = TimestampNs::FromRos(stamp);
  EXPECT_TRUE(t.valid);
  EXPECT_EQ(t.ns, 0);
  EXPECT_EQ(t.to_ms(), 0);

  const TimestampNs from_ms = TimestampNs::FromMs(0);
  EXPECT_TRUE(from_ms.valid);
  EXPECT_EQ(from_ms.ns, 0);
}

TEST(TimestampB1, InvalidDistinctFromZero)
{
  const TimestampNs inv = TimestampNs::Invalid();
  EXPECT_FALSE(inv.valid);
  EXPECT_EQ(inv.to_ms(), 0);
  EXPECT_TRUE(std::isnan(timestamp_delta_seconds(inv, TimestampNs::FromMs(1))));
}

TEST(TimestampB1, DeltaSeconds)
{
  const TimestampNs a = TimestampNs::FromMs(2000);
  const TimestampNs b = TimestampNs::FromMs(500);
  EXPECT_NEAR(timestamp_delta_seconds(a, b), 1.5, 1e-12);
}

TEST(TimestampB1, MsRoundTrip)
{
  const TimestampNs t = TimestampNs::FromMs(42);
  EXPECT_TRUE(t.valid);
  EXPECT_EQ(t.ns, 42LL * 1000000LL);
  EXPECT_EQ(t.to_ms(), 42);
}

TEST(TimestampB1, DataCopyPreservesNs)
{
  DATA dat;
  dat.data_type = "frame";
  const TimestampNs t = TimestampNs::FromRos(
    [] {
      builtin_interfaces::msg::Time s;
      s.sec = 1;
      s.nanosec = 500000u;  // 0.5 ms
      return s;
    }());
  assign_acquisition_time(dat.frame.time, dat.frame.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);

  DATA copy = dat;  // ManageBuffer-style copy
  EXPECT_TRUE(copy.frame.time_ns.valid);
  EXPECT_EQ(copy.frame.time_ns.ns, t.ns);
  EXPECT_EQ(copy.time_ns.ns, t.ns);
  EXPECT_EQ(copy.time, t.to_ms());
  EXPECT_EQ(data_acquisition_time(copy).ns, t.ns);
}

TEST(TimestampB1, ImuConversionPreservesNs)
{
  sensor_msgs::msg::Imu msg;
  msg.header.stamp.sec = 5;
  msg.header.stamp.nanosec = 250000u;
  msg.orientation.w = 1.0;
  msg.orientation.x = 0.0;
  msg.orientation.y = 0.0;
  msg.orientation.z = 0.0;
  msg.orientation_covariance[0] = 0.0;

  localslam::conversions::AttObs att;
  ASSERT_TRUE(localslam::conversions::imu_to_internal_att(msg, att));
  EXPECT_TRUE(att.time_ns.valid);
  EXPECT_EQ(att.time_ns.ns, 5LL * 1000000000LL + 250000LL);
  EXPECT_EQ(att.time, att.time_ns.to_ms());
}

TEST(TimestampB1, ConsumedTimeDoesNotLatchAuthoritativeWithoutInit)
{
  parameters par = make_test_par();
  EKF ekf(par);
  EXPECT_FALSE(ekf.state_time_authoritative());
  EXPECT_FALSE(ekf.state_time().valid);
  EXPECT_FALSE(ekf.last_consumed_measurement_time().valid);

  DATA dat;
  dat.data_type = "attitude";
  const TimestampNs t = TimestampNs::FromMs(1234);
  assign_acquisition_time(dat.att.time, dat.att.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  ekf.note_consumed_measurement_time(dat);

  EXPECT_TRUE(ekf.last_consumed_measurement_time().valid);
  EXPECT_EQ(ekf.last_consumed_measurement_time().ns, t.ns);
  EXPECT_FALSE(ekf.state_time_authoritative());
  EXPECT_FALSE(ekf.state_time().valid);
}

TEST(TimestampB1, EkfTemporalClearedOnResetAndEpoch)
{
  parameters par = make_test_par();
  EKF ekf(par);

  DATA dat;
  dat.data_type = "alt";
  const TimestampNs t = TimestampNs::FromMs(999);
  assign_acquisition_time(dat.alt.time, dat.alt.time_ns, t);
  assign_acquisition_time(dat.time, dat.time_ns, t);
  ekf.note_consumed_measurement_time(dat);
  ASSERT_TRUE(ekf.last_consumed_measurement_time().valid);

  ekf.set_ekf_initialized_statet(false);
  EXPECT_FALSE(ekf.last_consumed_measurement_time().valid);
  EXPECT_FALSE(ekf.state_time_authoritative());

  ekf.note_consumed_measurement_time(dat);
  ASSERT_TRUE(ekf.last_consumed_measurement_time().valid);

  slam_identity::UuidBytes sid{};
  ekf.set_reference_identity(sid, 2);
  EXPECT_FALSE(ekf.last_consumed_measurement_time().valid);
  EXPECT_FALSE(ekf.state_time_authoritative());
}
