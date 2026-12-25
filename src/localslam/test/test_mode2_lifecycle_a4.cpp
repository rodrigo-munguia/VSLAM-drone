/**
 * VSLAM-LS-INIT-A4: Mode 2 aiding lifecycle, cutoff, commanded handover.
 */

#include <cmath>
#include <limits>

#include <gtest/gtest.h>
#include <armadillo>

#include "ekf.hpp"
#include "localslam_types.hpp"
#include "parameters.hpp"

namespace
{

parameters make_par()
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
  par.Initialization_mode = "navigation_aided";
  par.Initialization_handover_policy = "fixed_duration";
  par.Initialization_aiding_duration_s = 2.0;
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
  par.Sigma_att_update = 0.3;
  par.Sigma_att_yaw_update = 0.3;
  par.Sigma_position_update_xy = 0.5;
  par.Sigma_w = 0.1;
  par.Sigma_a = 4.0;
  par.Tau_r = 1.0;
  par.Tau_p = 1.0e17;
  par.Stats = false;
  return par;
}

DATA make_att(long int time_ms)
{
  DATA dat;
  dat.data_type = "attitude";
  dat.att.roll = 0.f;
  dat.att.pitch = 0.f;
  dat.att.yaw = 0.f;
  dat.att.time = time_ms;
  dat.time = time_ms;
  return dat;
}

}  // namespace

TEST(Mode2LifecycleA4, FixedDurationCutoffRejectsAtAndAfter)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat = make_att(1000);
  ekf.system_init_c1_orientation(dat, 0.0, 0.0, 0.0);
  ASSERT_TRUE(ekf.set_external_xy_origin_at_t0(0.0, 0.0));
  ekf.seed_position_xy_variance(100.0);

  const int64_t t0 = 1'000'000'000LL;
  const int64_t t_cut = t0 + 2'000'000'000LL;  // +2 s
  ekf.begin_external_xy_aiding(t0, t_cut);
  ASSERT_TRUE(ekf.external_xy_aiding_active());

  EXPECT_TRUE(ekf.External_xy_n_observe(1.0, 0.0, t_cut - 1));
  EXPECT_EQ(ekf.external_xy_fused_count(), 1u);
  EXPECT_EQ(ekf.external_xy_last_fused_ns(), t_cut - 1);

  // Exactly at cutoff: reject and complete handover
  EXPECT_FALSE(ekf.External_xy_n_observe(2.0, 0.0, t_cut));
  EXPECT_TRUE(ekf.external_xy_handover_completed());
  EXPECT_FALSE(ekf.external_xy_aiding_active());
  EXPECT_EQ(ekf.external_xy_fused_count(), 1u);
  EXPECT_GE(ekf.external_xy_rejected_post_cut(), 1u);

  // After cutoff: still no fuse
  EXPECT_FALSE(ekf.External_xy_n_observe(3.0, 0.0, t_cut + 100));
  EXPECT_EQ(ekf.external_xy_fused_count(), 1u);
}

TEST(Mode2LifecycleA4, CommandedCutoffNeverExtends)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat = make_att(1000);
  ekf.system_init_c1_orientation(dat, 0.0, 0.0, 0.0);
  ekf.set_external_xy_origin_at_t0(0.0, 0.0);
  ekf.seed_position_xy_variance(100.0);

  const int64_t t0 = 5'000'000'000LL;
  ekf.begin_external_xy_aiding(t0, /*t_cut=*/-1);
  EXPECT_TRUE(ekf.latch_external_xy_cutoff(t0 + 1'000'000'000LL, "external_command"));
  EXPECT_EQ(ekf.external_xy_t_cut_ns(), t0 + 1'000'000'000LL);

  // Later command must not extend
  EXPECT_FALSE(
    ekf.latch_external_xy_cutoff(t0 + 5'000'000'000LL, "external_command"));
  EXPECT_EQ(ekf.external_xy_t_cut_ns(), t0 + 1'000'000'000LL);

  // Earlier cut is accepted
  EXPECT_TRUE(
    ekf.latch_external_xy_cutoff(t0 + 500'000'000LL, "external_command_early"));
  EXPECT_EQ(ekf.external_xy_t_cut_ns(), t0 + 500'000'000LL);
}

TEST(Mode2LifecycleA4, StateTimeCompletesHandoverWithoutPostCutFuse)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat = make_att(1000);
  ekf.system_init_c1_orientation(dat, 0.0, 0.0, 0.0);
  ekf.set_external_xy_origin_at_t0(0.0, 0.0);
  ekf.seed_position_xy_variance(100.0);

  const int64_t t0 = 10'000'000'000LL;
  const int64_t t_cut = t0 + 1'000'000'000LL;
  ekf.begin_external_xy_aiding(t0, t_cut);
  EXPECT_TRUE(ekf.External_xy_n_observe(0.5, -0.5, t0 + 100'000'000LL));

  EXPECT_TRUE(ekf.maybe_complete_external_xy_handover(t_cut, "state_time_cutoff"));
  EXPECT_TRUE(ekf.external_xy_handover_completed());
  EXPECT_FALSE(ekf.external_xy_aiding_active());
  EXPECT_FALSE(ekf.External_xy_n_observe(9.0, 9.0, t_cut + 1));
  EXPECT_EQ(ekf.external_xy_fused_count(), 1u);
}

TEST(Mode2LifecycleA4, ResetClearsLifecycle)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat = make_att(1000);
  ekf.system_init_c1_orientation(dat, 0.0, 0.0, 0.0);
  ekf.set_external_xy_origin_at_t0(1.0, 2.0);
  ekf.begin_external_xy_aiding(1000, 2000);
  ekf.External_xy_n_observe(1.1, 2.1, 1500);
  ASSERT_TRUE(ekf.external_xy_aiding_active());

  DATA dat2 = make_att(3000);
  ekf.system_init_c1_orientation(dat2, 0.0, 0.0, 0.1);
  EXPECT_FALSE(ekf.external_xy_aiding_active());
  EXPECT_TRUE(ekf.external_xy_origin_pending());
  EXPECT_FALSE(ekf.external_xy_handover_completed());
  EXPECT_EQ(ekf.external_xy_fused_count(), 0u);
  EXPECT_EQ(ekf.external_xy_t_cut_ns(), -1);
}

TEST(Mode2LifecycleA4, InactiveAidingIgnoresXy)
{
  parameters par = make_par();
  par.Initialization_mode = "legacy_instant";
  EKF ekf(par);
  DATA dat = make_att(1000);
  ekf.system_init(dat);
  ekf.set_external_xy_origin_at_t0(0.0, 0.0);
  // Never begin aiding
  EXPECT_FALSE(ekf.External_xy_n_observe(1.0, 1.0, 1000));
  EXPECT_EQ(ekf.external_xy_fused_count(), 0u);
}
