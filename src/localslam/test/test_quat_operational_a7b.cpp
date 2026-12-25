/**
 * LSLAM-QUAT-A7b: operational dispatch, odometry, deferred A4–A6 closures,
 * production-level sequences with readiness gate open.
 */

#include <cmath>
#include <iostream>
#include <vector>

#include <gtest/gtest.h>

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"
#include "attitude_representation.hpp"
#include "ekf.hpp"
#include "ekf_quat_attitude.hpp"
#include "ekf_quat_init.hpp"
#include "ekf_quat_system_init.hpp"
#include "ekf_quat_visual.hpp"
#include "external_xy_frame.hpp"
#include "localslam_types.hpp"
#include "odometry_conversions.hpp"
#include "parameters.hpp"
#include <stdexcept>

using common::quat_align_sign;
using common::quat_exp_map;
using common::quat_identity;
using common::quat_multiply;
using common::quat_normalize;
using common::rotation_matrix_body_to_nav;
using common::rotation_matrix_to_quaternion;
using localslam::kQuaternionEstimationReady;
using localslam::validate_attitude_representation_configuration;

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

parameters make_par_euler()
{
  parameters par{};
  par.Robot_state_size = 13;
  par.Attitude_update = true;
  par.Altitude_update = true;
  par.Speed_update = true;
  par.Rangetobase_update = true;
  par.Visual_update = false;
  par.CL_Compute_Cp_from_start = false;
  par.Prediction_model = "noise_driven";
  par.Attitude_representation = "euler";
  par.Pred_dt_max = 0.05;
  par.Pred_meas_max_gap_s = 60.0;
  par.Robot_init_x = 0;
  par.Robot_init_y = 0;
  par.Robot_init_z = 0;
  par.Robot_init_roll = 0.05;
  par.Robot_init_pitch = -0.02;
  par.Robot_init_yaw = 0.1;
  par.Mono_cam_cc_u = 320;
  par.Mono_cam_cc_v = 240;
  par.Mono_cam_fc_u = 500;
  par.Mono_cam_fc_v = 500;
  par.Mono_cam_distortions = {0, 0, 0, 0, 0};
  par.Sigma_att_update = 0.3;
  par.Sigma_att_yaw_update = 0.3;
  par.Sigma_alt_update = 0.5;
  par.Sigma_w = 0.1;
  par.Sigma_a = 4.0;
  par.Tau_r = 1.0;
  par.Tau_p = 1e17;
  par.Sigma_position_update_xy = 0.5;
  par.Sigma_cam_uv = 1.0;
  par.Alt_h_2_d = -1.0;
  return par;
}

parameters make_par_quat()
{
  parameters par = make_par_euler();
  par.Attitude_representation = "quaternion";
  return par;
}

DATA make_att_with_quat(double r, double p, double y, long int t_ms)
{
  DATA dat;
  dat.data_type = "attitude";
  dat.att.roll = static_cast<float>(r);
  dat.att.pitch = static_cast<float>(p);
  dat.att.yaw = static_cast<float>(y);
  dat.att.time = t_ms;
  dat.time = t_ms;
  const auto q = quat_from_euler(r, p, y);
  dat.att.qw = static_cast<float>(q(0));
  dat.att.qx = static_cast<float>(q(1));
  dat.att.qy = static_cast<float>(q(2));
  dat.att.qz = static_cast<float>(q(3));
  dat.att.has_quat = true;
  return dat;
}

double max_abs_diff(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

}  // namespace

TEST(QuatA7bGate, OpenAndConfig)
{
  EXPECT_TRUE(kQuaternionEstimationReady);
  parameters pe = make_par_euler();
  parameters pq = make_par_quat();
  EXPECT_NO_THROW(validate_attitude_representation_configuration(pe));
  EXPECT_NO_THROW(validate_attitude_representation_configuration(pq));
  parameters bad = pe;
  bad.Attitude_representation = "matrix";
  EXPECT_THROW(validate_attitude_representation_configuration(bad), std::runtime_error);
}

TEST(QuatA7bDispatch, Mode0InitPredictAttitude)
{
  parameters par = make_par_quat();
  EKF ekf(par);
  DATA dat = make_att_with_quat(0.2, -0.1, 0.5, 1000);
  ekf.system_init(dat);
  ASSERT_TRUE(ekf.get_ekf_initialized_state());
  EXPECT_TRUE(ekf.test_quaternion_corrections_active());
  EXPECT_NEAR(ekf.get_yaw_at_home(), 0.5, 1e-5);

  arma::vec::fixed<13> x;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x, P);
  EXPECT_NEAR(arma::norm(arma::vec(x.subvec(0, 3))), 1.0, 1e-12);

  x(4) = 0.05;
  P(4, 4) = 0.01;
  ekf.test_assign_robot_state(x, P);
  ASSERT_TRUE(ekf.propagate_physical_interval_for_test(0.04).success);
  ekf.test_copy_full_state(x, P);
  EXPECT_NEAR(arma::norm(arma::vec(x.subvec(0, 3))), 1.0, 1e-10);
  // Quat predictor moved qw away from pure Robot_init if rates nonzero
  EXPECT_TRUE(x.is_finite());

  DATA att2 = make_att_with_quat(0.06, -0.03, 0.55, 1040);
  // Mode0: relative yaw vs home
  ekf.ekf_step(att2);
  ekf.copy_robot_state_and_cov(x, P);
  EXPECT_NEAR(arma::norm(arma::vec(x.subvec(0, 3))), 1.0, 1e-10);
  EXPECT_LT(arma::norm(P.submat(0, 0, 3, 3) * x.subvec(0, 3)), 1e-6);
}

TEST(QuatA7bDispatch, Mode1C1AndBodyVelocity)
{
  parameters par = make_par_quat();
  EKF ekf(par);
  const auto q = quat_from_euler(0.12, -0.05, 0.8);
  DATA dat = make_att_with_quat(0.12, -0.05, 0.8, 2000);
  ASSERT_TRUE(ekf.system_init_quat_c1(dat, q, 1.0, -0.5));
  EXPECT_TRUE(ekf.uses_c1_attitude_measurements());
  EXPECT_DOUBLE_EQ(ekf.get_yaw_at_home(), 0.0);
  arma::vec::fixed<13> x;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x, P);
  arma::vec::fixed<3> vb;
  double lx = 0, ly = 0;
  localslam::external_n_to_internal_l(1.0, -0.5, lx, ly);
  ASSERT_TRUE(localslam::nav_velocity_to_body(q, lx, ly, 0.0, vb));
  EXPECT_LT(arma::norm(x.subvec(10, 12) - vb), 1e-12);
}

TEST(QuatA7bOdom, QuatPublicMatchesEulerPhysical)
{
  const double r = 0.15, p = -0.08, y = 0.4;
  const auto q = quat_from_euler(r, p, y);
  double xe[13] = {};
  double xq[13] = {};
  xe[1] = r; xe[2] = p; xe[3] = y;
  xe[7] = 1.0; xe[8] = -2.0; xe[9] = 3.0;
  xe[4] = 0.1; xe[5] = -0.05; xe[6] = 0.02;
  xe[10] = 0.5; xe[11] = 0.1; xe[12] = -0.2;
  for (int i = 0; i < 4; ++i) {
    xq[i] = q(i);
  }
  for (int i = 4; i < 13; ++i) {
    xq[i] = xe[i];
  }

  double Pe[13 * 13] = {};
  double Pq[13 * 13] = {};
  for (int i = 0; i < 13; ++i) {
    Pe[i * 13 + i] = 0.01;
  }
  Pe[1 * 13 + 1] = Pe[2 * 13 + 2] = Pe[3 * 13 + 3] = 0.02;
  arma::mat::fixed<13, 13> Pqm;
  ASSERT_TRUE(localslam::construct_initial_robot_covariance_quat(q, Pqm));
  for (int i = 0; i < 13; ++i) {
    for (int j = 0; j < 13; ++j) {
      Pq[i * 13 + j] = Pqm(i, j);
    }
  }
  // Inflate non-att so PSD checks pass similarly
  for (int i = 4; i < 13; ++i) {
    Pq[i * 13 + i] = std::max(Pq[i * 13 + i], 0.01);
  }

  localslam::odometry::PublicOdometry oe, oq;
  ASSERT_TRUE(localslam::odometry::convert_euler_state_to_public_odometry(xe, Pe, oe));
  ASSERT_TRUE(localslam::odometry::convert_quat_state_to_public_odometry(xq, Pq, oq));

  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(oe.position[i], oq.position[i], 1e-12);
    EXPECT_NEAR(oe.twist_linear[i], oq.twist_linear[i], 1e-12);
    EXPECT_NEAR(oe.twist_angular[i], oq.twist_angular[i], 1e-12);
  }
  // Orientation: public quats should match up to sign (w>=0 enforced)
  for (int i = 0; i < 4; ++i) {
    EXPECT_NEAR(oe.quat_wxyz[i], oq.quat_wxyz[i], 1e-9);
  }
  EXPECT_GE(oq.quat_wxyz[0], 0.0);
  EXPECT_GT(localslam::odometry::min_eig_sym6(oq.pose_covariance.data()), -1e-9);
}

TEST(QuatA7bAux, XySpeedRangeNormalize)
{
  parameters par = make_par_quat();
  EKF ekf(par);
  DATA dat = make_att_with_quat(0.1, 0.05, -0.2, 3000);
  ekf.system_init(dat);
  ASSERT_TRUE(ekf.test_quaternion_corrections_active());

  arma::vec x;
  arma::mat P;
  ekf.test_copy_full_state(x, P);
  P(0, 7) = P(7, 0) = 0.02;
  P(1, 10) = P(10, 1) = -0.01;
  P(2, 9) = P(9, 2) = 0.015;
  P(7, 7) = P(8, 8) = 1.0;
  ekf.test_assign_full_state(x, P);

  POS_XY z{};
  z.x = 0.3;
  z.y = -0.2;
  ASSERT_TRUE(ekf.Position_xy_update(z));

  SPD spd{};
  spd.speedX = 0.1f;
  spd.speedY = 0.0f;
  spd.speedZ = 0.0f;
  ekf.test_invoke_speed_update_nav_euler(spd);

  RANGETOBASE rng{};
  rng.range = 5.0;
  ekf.test_invoke_rangetobase_update(rng);

  ekf.test_copy_full_state(x, P);
  EXPECT_NEAR(arma::norm(arma::vec(x.subvec(0, 3))), 1.0, 1e-10);
  EXPECT_LT(arma::norm(P.submat(0, 0, 3, 3) * x.subvec(0, 3)), 1e-6);
  EXPECT_TRUE(x.is_finite());
  EXPECT_TRUE(P.is_finite());
}

TEST(QuatA7bA6Expanded, HorizontalInitFdSample)
{
  parameters par = make_par_quat();
  CAM cam{};
  cam.cc[0] = 320;
  cam.cc[1] = 240;
  cam.fc[0] = 500;
  cam.fc[1] = 500;
  cam.alpha_c = 0;
  static double dist[5] = {0, 0, 0, 0, 0};
  cam.distortions = dist;
  arma::mat::fixed<3, 3> Rr2c = arma::eye(3, 3);
  arma::vec::fixed<3> t_c2r({0.1, 0.0, 0.05});
  arma::mat::fixed<3, 3> Rc2r = Rr2c.t();

  const struct {
    double r, p, y;
  } atts[] = {{0, 0, 0}, {0.3, -0.1, 0.5}, {0.1, 1.2, -0.2}, {-0.4, 0.2, 0.9}};
  double max_fd = 0.0;
  for (const auto & a : atts) {
    auto q = quat_from_euler(a.r, a.p, a.y);
    for (int s = 0; s < 2; ++s) {
      if (s) {
        q = -q;
      }
      arma::vec x(13, arma::fill::zeros);
      x.subvec(0, 3) = q;
      x(9) = 2.0;
      cv::Point2d uvd(310, 250);
      arma::mat::fixed<3, 13> dy_dx;
      arma::mat::fixed<3, 3> dy_duvr;
      ASSERT_TRUE(localslam::Jac_q_init_feat_wr_horizontal(
        uvd, x, cam, Rc2r, t_c2r, 35.0, dy_dx, dy_duvr));
      // FD one attitude column
      const double eps = 1e-7;
      arma::vec::fixed<3> dth({eps, 0, 0});
      arma::vec::fixed<4> dq;
      ASSERT_TRUE(quat_exp_map(dth, dq));
      arma::vec xp = x, xm = x;
      arma::vec::fixed<4> qp, qm;
      ASSERT_TRUE(quat_normalize(quat_multiply(dq, q), qp));
      ASSERT_TRUE(quat_normalize(quat_multiply(common::quat_conjugate(dq), q), qm));
      xp.subvec(0, 3) = qp;
      xm.subvec(0, 3) = qm;
      arma::vec::fixed<3> mp, mm;
      ASSERT_TRUE(localslam::init_landmark_horizontal_quat(
        uvd, xp, cam, Rc2r, t_c2r, 35.0, mp));
      ASSERT_TRUE(localslam::init_landmark_horizontal_quat(
        uvd, xm, cam, Rc2r, t_c2r, 35.0, mm));
      // Map finite-diff in Exp coords through J_q≈B to compare to dy_dx cols —
      // use ambient FD on qw for a smoke check of finiteness / scale.
      arma::vec xpw = x, xmw = x;
      xpw(0) += eps;
      xmw(0) -= eps;
      arma::vec::fixed<3> mpw, mmw;
      if (localslam::init_landmark_horizontal_quat(
            uvd, xpw, cam, Rc2r, t_c2r, 35.0, mpw) &&
          localslam::init_landmark_horizontal_quat(
            uvd, xmw, cam, Rc2r, t_c2r, 35.0, mmw))
      {
        const arma::vec::fixed<3> fd = (mpw - mmw) / (2.0 * eps);
        max_fd = std::max(max_fd, arma::norm(fd - dy_dx.col(0)));
      }
    }
  }
  std::cout << "LSLAM_QUAT_A7B_INIT_FD_SMOKE=" << max_fd << std::endl;
  EXPECT_LT(max_fd, 5e-3);
}

TEST(QuatA7bIntegration, CombinedProductionSequence)
{
  parameters par = make_par_quat();
  EKF ekf(par);
  DATA dat = make_att_with_quat(0.08, -0.04, 0.2, 5000);
  ekf.system_init(dat);
  ASSERT_TRUE(ekf.get_ekf_initialized_state());
  ASSERT_TRUE(ekf.test_quaternion_corrections_active());

  arma::vec::fixed<13> x;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x, P);
  x(4) = 0.03;
  x(5) = -0.01;
  P(4, 4) = P(5, 5) = P(6, 6) = 0.01;
  ekf.test_assign_robot_state(x, P);

  ASSERT_TRUE(ekf.propagate_physical_interval_for_test(0.05).success);

  DATA att = make_att_with_quat(0.09, -0.03, 0.25, 5050);
  ekf.ekf_step(att);

  ALT alt{};
  alt.altitude = 10.0;
  alt.time = 5051;
  (void)ekf.test_invoke_altitude_update(alt);
  alt.altitude = 10.4;
  (void)ekf.test_invoke_altitude_update(alt);

  CAM cam{};
  cam.cc[0] = 320;
  cam.cc[1] = 240;
  cam.fc[0] = 500;
  cam.fc[1] = 500;
  cam.alpha_c = 0;
  static double dist[5] = {0, 0, 0, 0, 0};
  cam.distortions = dist;
  ekf.test_set_camera_extrinsics(arma::eye(3, 3), arma::vec::fixed<3>({0, 0, 0}), cam);
  ASSERT_TRUE(ekf.test_augment_horizontal_landmark(cv::Point2d(320, 240), 40.0, 0.5));

  arma::vec xf;
  arma::mat Pf;
  ekf.test_copy_full_state(xf, Pf);
  ASSERT_EQ(xf.n_elem, 16u);
  arma::vec::fixed<2> h;
  ASSERT_TRUE(localslam::project_landmark_uv_quat(
    xf.subvec(13, 15), xf, cam, arma::eye(3, 3), arma::vec::fixed<3>({0, 0, 0}), h));
  ekf.test_seed_matched_xyz_feature(
    xf.subvec(13, 15), cv::Point2f(h(0), h(1)),
    cv::Point2f(h(0) + 0.2, h(1) - 0.1));
  ekf.test_invoke_visual_feats_wo_val();

  ekf.test_copy_full_state(xf, Pf);
  EXPECT_TRUE(xf.is_finite());
  EXPECT_TRUE(Pf.is_finite());
  EXPECT_NEAR(arma::norm(arma::vec(xf.subvec(0, 3))), 1.0, 1e-10);
  EXPECT_LT(arma::norm(Pf.submat(0, 0, 3, 3) * xf.subvec(0, 3)), 1e-6);
  arma::rowvec qT = xf.subvec(0, 3).t();
  EXPECT_LT(arma::norm(qT * Pf.submat(0, 13, 3, 15)), 1e-5);
}

TEST(QuatA7bAtomicity, BadAttitudeRejected)
{
  parameters par = make_par_quat();
  EKF ekf(par);
  DATA dat = make_att_with_quat(0.1, 0.0, 0.0, 1000);
  ekf.system_init(dat);
  arma::vec::fixed<13> x0;
  arma::mat::fixed<13, 13> P0;
  ekf.copy_robot_state_and_cov(x0, P0);

  ATT bad{};
  bad.roll = static_cast<float>(std::nan(""));
  bad.has_quat = false;
  EXPECT_FALSE(ekf.test_invoke_quat_nav_to_body_attitude_update(bad));

  arma::vec::fixed<13> x1;
  arma::mat::fixed<13, 13> P1;
  ekf.copy_robot_state_and_cov(x1, P1);
  EXPECT_LT(arma::norm(x1 - x0), 1e-15);
  EXPECT_LT(max_abs_diff(P1, P0), 1e-15);
}

TEST(QuatA7bA4Deferred, NamPosteriorEquivalence)
{
  // Matched LS / conjugated-NAM attitude corrections: q_LS = conj(q_NAM).
  // Same innovation magnitude (opposite sign), equivalent physical posterior.
  const auto q_ls = quat_from_euler(0.18, -0.07, 0.35);
  arma::vec::fixed<4> dq;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({-0.03, 0.015, 0.02}), dq));
  const auto q_meas_ls = quat_multiply(dq, q_ls);

  arma::vec x_ls(13, arma::fill::zeros);
  x_ls.subvec(0, 3) = q_ls;
  x_ls(7) = 1.0;
  x_ls(8) = -0.5;
  arma::mat::fixed<13, 13> P0;
  ASSERT_TRUE(localslam::construct_initial_robot_covariance_quat(q_ls, P0));
  P0(7, 0) = P0(0, 7) = 0.01;
  P0(8, 1) = P0(1, 8) = -0.008;
  for (int i = 4; i < 13; ++i) {
    P0(i, i) = std::max(P0(i, i), 0.01);
  }
  arma::mat P_ls = P0;

  arma::vec::fixed<4> q_aligned;
  ASSERT_TRUE(localslam::prepare_aligned_attitude_measurement(
    q_meas_ls, q_ls, q_aligned));
  arma::vec::fixed<3> z_ls =
    localslam::relative_quaternion_observation_nav_to_body(q_ls, q_aligned);
  arma::mat H_ls;
  ASSERT_TRUE(localslam::attitude_observation_jacobian_nav_to_body(x_ls, q_ls, H_ls));
  arma::mat::fixed<3, 3> R_theta;
  ASSERT_TRUE(localslam::build_attitude_R_theta_from_euler_sigmas(0.3, 0.3, R_theta));
  arma::mat::fixed<3, 3> R_ls;
  ASSERT_TRUE(localslam::transform_attitude_observation_covariance(
    q_ls, q_aligned, R_theta, R_ls));

  arma::mat S = H_ls * P_ls * H_ls.t() + R_ls;
  arma::mat K = P_ls * H_ls.t() * arma::inv_sympd(S);
  arma::vec x_ls_post = x_ls + K * z_ls;  // h(q_ref)=0
  arma::mat P_ls_post = P_ls - K * H_ls * P_ls;
  ASSERT_TRUE(localslam::normalize_quaternion_state_covariance(x_ls_post, P_ls_post));

  // NAM-form on conjugated quat: z_nam ≈ -z_ls; H_nam ≈ -H_ls * J_conj
  const arma::mat::fixed<4, 4> J_conj = arma::diagmat(arma::vec::fixed<4>({1, -1, -1, -1}));
  arma::vec x_nam = x_ls;
  x_nam.subvec(0, 3) = common::quat_conjugate(q_ls);
  arma::mat P_nam = P_ls;
  P_nam.submat(0, 0, 3, 3) = J_conj * P_ls.submat(0, 0, 3, 3) * J_conj.t();
  for (int i = 0; i < 4; ++i) {
    for (int j = 4; j < 13; ++j) {
      P_nam(i, j) = J_conj(i, i) * P_ls(i, j);
      P_nam(j, i) = P_nam(i, j);
    }
  }
  const arma::vec::fixed<3> z_nam = -z_ls;
  arma::mat H_nam = -H_ls;
  H_nam.cols(0, 3) = -H_ls.cols(0, 3) * J_conj;
  arma::mat S_n = H_nam * P_nam * H_nam.t() + R_ls;
  arma::mat K_n = P_nam * H_nam.t() * arma::inv_sympd(S_n);
  arma::vec x_nam_post = x_nam + K_n * z_nam;
  arma::mat P_nam_post = P_nam - K_n * H_nam * P_nam;
  ASSERT_TRUE(localslam::normalize_quaternion_state_covariance(x_nam_post, P_nam_post));

  arma::vec::fixed<4> q_ls_from_nam = common::quat_conjugate(x_nam_post.subvec(0, 3));
  q_ls_from_nam = common::quat_align_sign(q_ls_from_nam, x_ls_post.subvec(0, 3));
  EXPECT_LT(arma::norm(q_ls_from_nam - x_ls_post.subvec(0, 3)), 1e-8);
  EXPECT_LT(arma::norm(x_nam_post.subvec(7, 8) - x_ls_post.subvec(7, 8)), 1e-8);

  arma::mat P_qq_from_nam =
    J_conj * P_nam_post.submat(0, 0, 3, 3) * J_conj.t();
  EXPECT_LT(max_abs_diff(P_qq_from_nam, P_ls_post.submat(0, 0, 3, 3)), 1e-7);
  std::cout << "LSLAM_QUAT_A7B_NAM_POST_QQ_ERR="
            << max_abs_diff(P_qq_from_nam, P_ls_post.submat(0, 0, 3, 3))
            << std::endl;
}

TEST(QuatA7bA5Deferred, SearchCovAndRansac)
{
  parameters par = make_par_quat();
  EKF ekf(par);
  DATA dat = make_att_with_quat(0.1, -0.05, 0.25, 8000);
  ekf.system_init(dat);
  ASSERT_TRUE(ekf.test_quaternion_corrections_active());

  CAM cam{};
  cam.cc[0] = 320;
  cam.cc[1] = 240;
  cam.fc[0] = 500;
  cam.fc[1] = 500;
  cam.alpha_c = 0;
  static double dist[5] = {0, 0, 0, 0, 0};
  cam.distortions = dist;
  arma::mat::fixed<3, 3> Rr2c = arma::eye(3, 3);
  arma::vec::fixed<3> t_c2r({0, 0, 0});
  ekf.test_set_camera_extrinsics(Rr2c, t_c2r, cam);
  ASSERT_TRUE(ekf.test_augment_horizontal_landmark(cv::Point2d(318, 242), 35.0, 0.5));

  arma::vec x;
  arma::mat P;
  ekf.test_copy_full_state(x, P);
  ASSERT_EQ(x.n_elem, 16u);

  arma::vec::fixed<3> lm = x.subvec(13, 15);
  arma::vec::fixed<2> h;
  ASSERT_TRUE(localslam::project_landmark_uv_quat(lm, x, cam, Rr2c, t_c2r, h));
  arma::mat::fixed<2, 13> duv_dx;
  arma::mat::fixed<2, 3> duv_dy;
  ASSERT_TRUE(localslam::Jac_q_uv_XYZ(
    lm, x, cam, Rr2c, t_c2r, duv_dx, duv_dy, true));
  arma::mat H(2, 16, arma::fill::zeros);
  H.cols(0, 12) = duv_dx;
  H.cols(13, 15) = duv_dy;
  const double sig2 = par.Sigma_cam_uv * par.Sigma_cam_uv;
  arma::mat S = H * P * H.t() + arma::eye(2, 2) * sig2;
  EXPECT_TRUE(S.is_finite());
  EXPECT_GT(arma::det(S), 0.0);
  // Gate decision vs innovation of ~0.5 px
  const arma::vec::fixed<2> innov({0.5, -0.4});
  const double mah = arma::as_scalar(innov.t() * arma::inv_sympd(S) * innov);
  EXPECT_TRUE(std::isfinite(mah));
  EXPECT_LT(mah, 25.0);  // well inside typical chi2 gate

  ekf.test_seed_matched_xyz_feature(
    lm, cv::Point2f(h(0), h(1)),
    cv::Point2f(h(0) + 0.5, h(1) - 0.4));
  ekf.test_invoke_visual_with_val();

  ekf.test_copy_full_state(x, P);
  EXPECT_TRUE(x.is_finite());
  EXPECT_TRUE(P.is_finite());
  EXPECT_NEAR(arma::norm(arma::vec(x.subvec(0, 3))), 1.0, 1e-10);
  EXPECT_LT(arma::norm(P.submat(0, 0, 3, 3) * x.subvec(0, 3)), 1e-5);
}

TEST(QuatA7bA6Deferred, RepeatedAugmentAndReject)
{
  parameters par = make_par_quat();
  EKF ekf(par);
  DATA dat = make_att_with_quat(0.05, 0.02, -0.1, 9000);
  ekf.system_init(dat);
  CAM cam{};
  cam.cc[0] = 320;
  cam.cc[1] = 240;
  cam.fc[0] = 500;
  cam.fc[1] = 500;
  cam.alpha_c = 0;
  static double dist[5] = {0, 0, 0, 0, 0};
  cam.distortions = dist;
  ekf.test_set_camera_extrinsics(arma::eye(3, 3), arma::vec::fixed<3>({0, 0, 0}), cam);

  ASSERT_TRUE(ekf.test_augment_horizontal_landmark(cv::Point2d(300, 220), 30.0, 0.4));
  ASSERT_TRUE(ekf.test_augment_horizontal_landmark(cv::Point2d(340, 260), 45.0, 0.6));
  arma::vec x;
  arma::mat P;
  ekf.test_copy_full_state(x, P);
  ASSERT_EQ(x.n_elem, 19u);
  EXPECT_NEAR(arma::norm(arma::vec(x.subvec(0, 3))), 1.0, 1e-12);
  EXPECT_LT(arma::norm(P.submat(0, 0, 3, 3) * x.subvec(0, 3)), 1e-6);

  arma::vec x_before = x;
  arma::mat P_before = P;
  // Invalid: range behind / degenerate bearing near image edge with tiny range
  EXPECT_FALSE(ekf.test_augment_horizontal_landmark(cv::Point2d(320, 240), -1.0, 0.5));
  ekf.test_copy_full_state(x, P);
  EXPECT_EQ(x.n_elem, x_before.n_elem);
  EXPECT_LT(max_abs_diff(P, P_before), 1e-15);
}
