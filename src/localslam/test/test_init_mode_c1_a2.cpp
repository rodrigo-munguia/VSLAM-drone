/**
 * VSLAM-LS-INIT-A2: Mode 0 vs C1 init and attitude measurement convention.
 */

#include <cmath>

#include <gtest/gtest.h>
#include <armadillo>

#include "ekf.hpp"
#include "localslam_types.hpp"
#include "odometry_conversions.hpp"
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

TEST(InitModeC1A2, HistoricalVelocityUsesBodyAxesAndPreservesCovariance)
{
  for (const auto *mode : {"historical_attitude", "navigation_aided"}) {
    for (double yaw : {0.0, M_PI / 2.0, -M_PI / 2.0, M_PI, 0.73}) {
      auto par = make_par();
      par.Initialization_mode = mode;
      par.Robot_init_y = 3.0;
      EKF seeded(par);
      EKF fallback(par);
      constexpr double roll = 0.17, pitch = -0.23, east = -7.0, north = 15.0;
      DATA dat = make_att(roll, pitch, yaw, 3000);
      seeded.system_init_c1_orientation(dat, roll, pitch, yaw, east, north);
      fallback.system_init_c1_orientation(dat, roll, pitch, yaw);
      arma::vec::fixed<13> state, zero_state;
      arma::mat::fixed<13,13> covariance, zero_covariance;
      seeded.copy_robot_state_and_cov(state, covariance);
      fallback.copy_robot_state_and_cov(zero_state, zero_covariance);
      EXPECT_TRUE(arma::approx_equal(covariance, zero_covariance, "absdiff", 0.0));
      EXPECT_TRUE(arma::approx_equal(state.head(10), zero_state.head(10), "absdiff", 0.0));
      EXPECT_DOUBLE_EQ(arma::norm(zero_state.tail(3)), 0.0);

      // Independently rotate by inverse yaw, pitch, and roll in that order.
      const double rotated_x = east*std::cos(yaw) - north*std::sin(yaw);
      const double rotated_y = -east*std::sin(yaw) - north*std::cos(yaw);
      const double tilted_z = rotated_x*std::sin(pitch);
      const double expected_x = rotated_x*std::cos(pitch);
      const double expected_y = rotated_y*std::cos(roll) + tilted_z*std::sin(roll);
      const double expected_z = -rotated_y*std::sin(roll) + tilted_z*std::cos(roll);
      EXPECT_NEAR(state(10), expected_x, 1e-12);
      EXPECT_NEAR(state(11), expected_y, 1e-12);
      EXPECT_NEAR(state(12), expected_z, 1e-12);

      double row_major_covariance[169];
      for (int i = 0; i < 13; ++i) {
        for (int j = 0; j < 13; ++j) {
          row_major_covariance[13*i+j] = covariance(i,j);
        }
      }
      localslam::odometry::PublicOdometry odometry;
      ASSERT_TRUE(localslam::odometry::convert_euler_state_to_public_odometry(
        state.memptr(), row_major_covariance, odometry));
      EXPECT_NEAR(odometry.twist_linear[0], expected_x, 1e-12);
      EXPECT_NEAR(odometry.twist_linear[1], -expected_y, 1e-12);
      EXPECT_NEAR(odometry.twist_linear[2], -expected_z, 1e-12);
    }
  }
}

TEST(InitModeC1A2, EulerAhrsBoundaryUsesSmallCorrectionAcrossCompleteTurns)
{
  const double d = M_PI / 1800;  // 0.1 degree.
  struct Boundary {double predicted; double measured; double residual;};
  const Boundary cases[] = {
    {2*M_PI-d, d, 2*d},
    {-2*M_PI+d, -d, -2*d},
    {M_PI-d, -M_PI+d, 2*d},
    {-M_PI+d, M_PI-d, -2*d},
    {6*M_PI+0.2, 0.2, 0.0},
    {-8*M_PI+0.2, 0.2, 0.0},
  };
  for (const auto & item : cases) {
    auto par = make_par();
    EKF ekf(par);
    DATA dat = make_att(0.0,0.0,0.0,2000);
    ekf.system_init_c1_orientation(dat,0.,0.,0.);
    arma::vec::fixed<13> state(arma::fill::zeros);
    arma::mat::fixed<13,13> covariance(arma::fill::eye);
    state(3) = item.predicted;
    covariance(7,3) = covariance(3,7) = .5;
    ekf.test_assign_robot_state(state,covariance);
    DATA measurement = make_att(0.0, 0.0, item.measured, 2000);
    ekf.ekf_step(measurement);
    ekf.copy_robot_state_and_cov(state,covariance);
    EXPECT_NEAR(state(7),.5*item.residual/(1+par.Sigma_att_yaw_update*
                                         par.Sigma_att_yaw_update),1e-7);
    EXPECT_NEAR(state(3)-item.predicted,item.residual/(1+par.Sigma_att_yaw_update*
                                                      par.Sigma_att_yaw_update),1e-7);
  }
}

TEST(InitModeC1A2, EulerAhrsRollUsesSmallCorrectionAtBranchCut)
{
  auto par = make_par();
  EKF ekf(par);
  DATA dat = make_att(0.0,0.0,0.0,2000);
  ekf.system_init_c1_orientation(dat,0.,0.,0.);
  arma::vec::fixed<13> state(arma::fill::zeros);
  arma::mat::fixed<13,13> covariance(arma::fill::eye);
  state(1) = M_PI-.002;
  covariance(8,1) = covariance(1,8) = .4;
  ekf.test_assign_robot_state(state,covariance);
  DATA measurement = make_att(-M_PI+.002, 0.0, 0.0, 2000);
  ekf.ekf_step(measurement);
  ekf.copy_robot_state_and_cov(state,covariance);
  EXPECT_NEAR(state(8),.4*.004/(1+par.Sigma_att_update*par.Sigma_att_update),1e-7);
}
