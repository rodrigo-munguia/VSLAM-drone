/**
 * VSLAM-LS-INIT-A3: EKF XY update, delayed origin, nonzero-yaw C1 frame.
 */

#include <cmath>
#include <limits>

#include <gtest/gtest.h>
#include <armadillo>

#include "ekf.hpp"
#include "external_xy_frame.hpp"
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
  par.Initialization_mode = "legacy_instant";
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

DATA make_att(double yaw, long int time_ms)
{
  DATA dat;
  dat.data_type = "attitude";
  dat.att.roll = 0.f;
  dat.att.pitch = 0.f;
  dat.att.yaw = static_cast<float>(yaw);
  dat.att.time = time_ms;
  dat.time = time_ms;
  return dat;
}

}  // namespace

TEST(ExternalXyEkfA3, DirectInternalUpdateCorrectsXy)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat = make_att(0.0, 1000);
  ekf.system_init_c1_orientation(dat, 0.0, 0.0, 0.0);
  ASSERT_TRUE(ekf.get_ekf_initialized_state());
  ekf.seed_position_xy_variance(100.0);

  arma::vec::fixed<13> x0;
  arma::mat::fixed<13, 13> P0;
  ekf.copy_robot_state_and_cov(x0, P0);
  ekf.set_external_xy_aiding_active(true);
  ASSERT_TRUE(ekf.set_external_xy_origin_at_t0(0.0, 0.0));

  // Observe N=(2,-3) → L=(2,3)
  ASSERT_TRUE(ekf.External_xy_n_observe(2.0, -3.0));
  arma::vec::fixed<13> x1;
  arma::mat::fixed<13, 13> P1;
  ekf.copy_robot_state_and_cov(x1, P1);
  EXPECT_NEAR(x1(7), 2.0, 0.05);
  EXPECT_NEAR(x1(8), 3.0, 0.05);
  EXPECT_LT(P1(7, 7), P0(7, 7));
  EXPECT_LT(P1(8, 8), P0(8, 8));
  // Z not observed
  EXPECT_NEAR(x1(9), x0(9), 1e-12);
}

TEST(ExternalXyEkfA3, RejectNonFiniteAndInactiveAiding)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat = make_att(0.0, 1000);
  ekf.system_init_c1_orientation(dat, 0.0, 0.0, 0.0);
  ekf.set_external_xy_origin_at_t0(0.0, 0.0);
  EXPECT_FALSE(ekf.External_xy_n_observe(1.0, 1.0));  // aiding off
  ekf.set_external_xy_aiding_active(true);
  EXPECT_FALSE(ekf.External_xy_n_observe(std::numeric_limits<double>::quiet_NaN(), 1.0));
  POS_XY z;
  z.x = std::numeric_limits<double>::quiet_NaN();
  z.y = 0.0;
  EXPECT_FALSE(ekf.Position_xy_update(z));
}

TEST(ExternalXyEkfA3, DelayedOriginDoesNotShrinkCovariance)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat = make_att(0.0, 1000);
  ekf.system_init_c1_orientation(dat, 0.0, 0.0, M_PI / 2.0);
  ekf.seed_position_xy_variance(4.0);
  ekf.set_external_xy_aiding_active(true);
  ASSERT_TRUE(ekf.external_xy_origin_pending());

  arma::vec::fixed<13> x0;
  arma::mat::fixed<13, 13> P0;
  ekf.copy_robot_state_and_cov(x0, P0);

  // First observe registers delayed origin only.
  ASSERT_TRUE(ekf.External_xy_n_observe(10.0, 20.0));
  EXPECT_TRUE(ekf.external_xy_origin_ready());
  EXPECT_TRUE(ekf.external_xy_used_delayed_origin());

  arma::vec::fixed<13> x1;
  arma::mat::fixed<13, 13> P1;
  ekf.copy_robot_state_and_cov(x1, P1);
  EXPECT_NEAR(x1(7), x0(7), 1e-12);
  EXPECT_NEAR(x1(8), x0(8), 1e-12);
  EXPECT_NEAR(P1(7, 7), P0(7, 7), 1e-12);
  EXPECT_NEAR(P1(8, 8), P0(8, 8), 1e-12);

  // Subsequent relative motion in N: ΔN=(1,0) → ΔL=(1,0)
  ASSERT_TRUE(ekf.External_xy_n_observe(11.0, 20.0));
  arma::vec::fixed<13> x2;
  arma::mat::fixed<13, 13> P2;
  ekf.copy_robot_state_and_cov(x2, P2);
  EXPECT_NEAR(x2(7), x0(7) + 1.0, 0.15);
  EXPECT_NEAR(x2(8), x0(8), 0.15);
}

TEST(ExternalXyEkfA3, NonzeroYawDoesNotRotateExternalXy)
{
  // C1 with ~90° yaw: external N axes stay fixed; C = diag(1,-1) only.
  parameters par = make_par();
  EKF ekf(par);
  const double yaw0 = M_PI / 2.0;
  DATA dat = make_att(yaw0, 1000);
  ekf.system_init_c1_orientation(dat, 0.0, 0.0, yaw0);
  ekf.seed_position_xy_variance(100.0);
  ekf.set_external_xy_aiding_active(true);
  ASSERT_TRUE(ekf.set_external_xy_origin_at_t0(100.0, 200.0));

  // ΔN = (3, 4) → z_L = (3, -4) regardless of yaw0
  double z_x = 0, z_y = 0;
  localslam::external_xy_measurement_internal(
    103.0, 204.0, 100.0, 200.0, 0.0, 0.0, z_x, z_y);
  EXPECT_NEAR(z_x, 3.0, 1e-12);
  EXPECT_NEAR(z_y, -4.0, 1e-12);

  ASSERT_TRUE(ekf.External_xy_n_observe(103.0, 204.0));
  arma::vec::fixed<13> x;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x, P);
  EXPECT_NEAR(x(7), 3.0, 0.05);
  EXPECT_NEAR(x(8), -4.0, 0.05);
  EXPECT_NEAR(x(3), yaw0, 1e-9);  // yaw unchanged by XY update
}

TEST(ExternalXyEkfA3, ResetClearsOriginAndAiding)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat = make_att(0.0, 1000);
  ekf.system_init_c1_orientation(dat, 0.0, 0.0, 0.0);
  ekf.set_external_xy_aiding_active(true);
  ekf.set_external_xy_origin_at_t0(1.0, 2.0);
  ASSERT_TRUE(ekf.external_xy_origin_ready());

  // Re-init clears origin/aiding
  DATA dat2 = make_att(0.1, 2000);
  ekf.system_init_c1_orientation(dat2, 0.1, 0.0, 0.2);
  EXPECT_FALSE(ekf.external_xy_aiding_active());
  EXPECT_TRUE(ekf.external_xy_origin_pending());
  EXPECT_FALSE(ekf.external_xy_origin_ready());
}
