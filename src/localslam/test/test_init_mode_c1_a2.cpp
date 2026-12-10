/**
 * VSLAM-LS-INIT-A2: Mode 0 vs C1 init and attitude measurement convention.
 */

#include <cmath>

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
  par.Sigma_w = 0.1;
  par.Sigma_a = 4.0;
  par.Tau_r = 1.0;
  par.Tau_p = 1.0e17;
  par.Stats = false;
  return par;
}

DATA make_att(double roll, double pitch, double yaw, long int time_ms)
{
  DATA dat;
  dat.data_type = "attitude";
  dat.att.roll = static_cast<float>(roll);
  dat.att.pitch = static_cast<float>(pitch);
  dat.att.yaw = static_cast<float>(yaw);
  dat.att.time = time_ms;
  dat.time = time_ms;
  return dat;
}

}  // namespace

TEST(InitModeC1A2, Mode0PreservesRelativeYawHome)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat = make_att(0.05, -0.02, 1.2, 1000);
  ekf.system_init(dat);
  ASSERT_TRUE(ekf.get_ekf_initialized_state());
  EXPECT_FALSE(ekf.uses_c1_attitude_measurements());
  EXPECT_NEAR(ekf.get_yaw_at_home(), 1.2, 1e-6);
  arma::vec::fixed<13> x;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x, P);
  EXPECT_NEAR(x(3), 0.0, 1e-9);  // Robot_init_yaw
  EXPECT_NEAR(x(7), 0.0, 1e-9);
  EXPECT_NEAR(x(8), 0.0, 1e-9);
}

TEST(InitModeC1A2, C1WritesActualOrientationAndZeroHome)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat = make_att(0.0, 0.0, 0.0, 2000);
  const double phi = 0.11;
  const double theta = -0.07;
  const double psi = 1.35;
  ekf.system_init_c1_orientation(dat, phi, theta, psi);
  ASSERT_TRUE(ekf.get_ekf_initialized_state());
  EXPECT_TRUE(ekf.uses_c1_attitude_measurements());
  EXPECT_DOUBLE_EQ(ekf.get_yaw_at_home(), 0.0);
  arma::vec::fixed<13> x;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x, P);
  EXPECT_NEAR(x(1), phi, 1e-12);
  EXPECT_NEAR(x(2), theta, 1e-12);
  EXPECT_NEAR(x(3), psi, 1e-12);
  EXPECT_NEAR(x(7), 0.0, 1e-12);
  EXPECT_NEAR(x(8), 0.0, 1e-12);
}

TEST(InitModeC1A2, C1AttitudeKeepsAbsoluteYawNearMeasurement)
{
  parameters par = make_par();
  EKF ekf(par);
  DATA dat0 = make_att(0.0, 0.0, 0.0, 0);
  const double psi0 = 1.0;
  ekf.system_init_c1_orientation(dat0, 0.0, 0.0, psi0);
  // Subsequent AHRS yaw near ψ0 should keep state near ψ0 (absolute z).
  DATA z = make_att(0.0, 0.0, psi0 + 0.02, 50);
  ekf.ekf_step(z);
  DATA z2 = make_att(0.0, 0.0, psi0 + 0.02, 100);
  ekf.ekf_step(z2);
  arma::vec::fixed<13> x;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x, P);
  EXPECT_NEAR(x(3), psi0 + 0.02, 0.05);
}
