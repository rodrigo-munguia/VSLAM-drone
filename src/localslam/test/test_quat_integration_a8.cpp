/**
 * LSLAM-QUAT-A8: Robotstate Euler pub boundary, config rejection, diag angles.
 */

#include <cmath>
#include <stdexcept>

#include <gtest/gtest.h>

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"
#include "attitude_representation.hpp"
#include "dynamic_diag.hpp"
#include "ekf.hpp"
#include "ekf_quat_ingress.hpp"
#include "ekf_quat_system_init.hpp"
#include "meas_time_config.hpp"
#include "parameters.hpp"

using common::rotation_matrix_body_to_nav;
using common::rotation_matrix_to_quaternion;

namespace
{

arma::mat::fixed<3, 3> euler_Rn2r(double r, double p, double y)
{
  double M[9];
  Euler_to_Ra2b_colum_major(r, p, y, M);
  return arma::mat::fixed<3, 3>(M);
}

arma::vec::fixed<4> quat_from_euler(double r, double p, double y)
{
  arma::vec::fixed<4> q;
  EXPECT_TRUE(rotation_matrix_to_quaternion(euler_Rn2r(r, p, y), q));
  return q;
}

}  // namespace

TEST(QuatA8Ingress, EulerFromQuatRoundTrip)
{
  const double cases[][3] = {
    {0.0, 0.0, 0.0}, {0.2, -0.1, 0.5}, {-0.3, 0.4, -0.8}, {0.1, 1.0, 0.2}};
  for (const auto & c : cases) {
    const auto q = quat_from_euler(c[0], c[1], c[2]);
    double r = 0, p = 0, y = 0;
    ASSERT_TRUE(localslam::euler_from_nav_to_body_quaternion(q, r, p, y));
    arma::mat::fixed<3, 3> R_q, R_e;
    ASSERT_TRUE(rotation_matrix_body_to_nav(q, R_q));
    R_e = euler_Rn2r(r, p, y);
    EXPECT_LT(arma::norm(R_q - R_e, "fro"), 1e-9) << "rpy=" << r << ',' << p << ',' << y;
  }
}

TEST(QuatA8Config, QuatPlusLegacyPredictRejected)
{
  parameters par{};
  par.Attitude_representation = "quaternion";
  par.Prediction_model = "odometry_vw_robot";
  EXPECT_THROW(localslam::validate_prediction_configuration(par), std::runtime_error);
  EXPECT_NO_THROW(localslam::validate_attitude_representation_configuration(par));
}

TEST(QuatCloseDefault, OmitSelectsQuaternionWithNoiseDriven)
{
  parameters par{};
  EXPECT_EQ(par.Attitude_representation, "quaternion");
  par.Prediction_model = "noise_driven";
  EXPECT_NO_THROW(localslam::validate_attitude_representation_configuration(par));
  EXPECT_NO_THROW(localslam::validate_prediction_configuration(par));
  EXPECT_EQ(
    localslam::attitude_representation_of(par),
    localslam::AttitudeRepresentation::Quaternion);
}

TEST(QuatCloseDefault, ExplicitEulerStillSupported)
{
  parameters par{};
  par.Attitude_representation = "euler";
  par.Prediction_model = "noise_driven";
  EXPECT_NO_THROW(localslam::validate_attitude_representation_configuration(par));
  EXPECT_NO_THROW(localslam::validate_prediction_configuration(par));
  EXPECT_EQ(
    localslam::attitude_representation_of(par),
    localslam::AttitudeRepresentation::Euler);
}

TEST(QuatA8Diag, SnapshotUsesPhysicalEuler)
{
  const auto q = quat_from_euler(0.15, -0.08, 0.4);
  arma::vec x(13, arma::fill::zeros);
  x.subvec(0, 3) = q;
  x(7) = 1.0;
  arma::mat::fixed<13, 13> P0;
  ASSERT_TRUE(localslam::construct_initial_robot_covariance_quat(q, P0));
  arma::mat P = P0;
  localslam::dynamic_diag::Row row;
  localslam::dynamic_diag::snapshot_state(row, x, P, true);
  EXPECT_NEAR(row.phi, 0.15, 1e-6);
  EXPECT_NEAR(row.theta, -0.08, 1e-6);
  EXPECT_NEAR(row.psi, 0.4, 1e-6);
  // Must not equal raw quat components
  EXPECT_GT(std::abs(row.phi - q(1)), 0.01);
  EXPECT_TRUE(std::isfinite(row.Ppp));
  EXPECT_GE(row.Ppp, 0.0);
}

TEST(QuatA8PublicState, InitPublishesEulerCompatibleLayout)
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Attitude_update = true;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "quaternion";
  par.Pred_dt_max = 0.05;
  par.Pred_meas_max_gap_s = 60.0;
  par.Robot_init_roll = 0.12;
  par.Robot_init_pitch = -0.05;
  par.Robot_init_yaw = 0.3;
  par.Mono_cam_distortions = {0, 0, 0, 0, 0};
  EKF ekf(par);
  DATA dat;
  dat.data_type = "attitude";
  dat.att.roll = 0.12f;
  dat.att.pitch = -0.05f;
  dat.att.yaw = 0.3f;
  dat.att.time = 1000;
  dat.time = 1000;
  const auto q = quat_from_euler(0.12, -0.05, 0.3);
  dat.att.qw = static_cast<float>(q(0));
  dat.att.qx = static_cast<float>(q(1));
  dat.att.qy = static_cast<float>(q(2));
  dat.att.qz = static_cast<float>(q(3));
  dat.att.has_quat = true;
  ekf.system_init(dat);
  ASSERT_TRUE(ekf.get_ekf_initialized_state());

  // Internal state is quaternion
  arma::vec::fixed<13> x_int;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x_int, P);
  EXPECT_NEAR(arma::norm(arma::vec(x_int.subvec(0, 3))), 1.0, 1e-12);

  // get_lslam_data public robot_state uses Euler layout
  auto slam = ekf.get_lslam_data();
  ASSERT_GE(slam.robot_state.size(), 4u);
  EXPECT_NEAR(slam.robot_state[0], 0.0, 1e-15);
  EXPECT_NEAR(slam.robot_state[1], 0.12, 1e-5);
  EXPECT_NEAR(slam.robot_state[2], -0.05, 1e-5);
  EXPECT_NEAR(slam.robot_state[3], 0.3, 1e-5);
  // Rn2r matches Robot_init attitude
  arma::mat::fixed<3, 3> R_ref = euler_Rn2r(0.12, -0.05, 0.3);
  EXPECT_LT(arma::norm(slam.Rn2r - R_ref, "fro"), 1e-8);
}
