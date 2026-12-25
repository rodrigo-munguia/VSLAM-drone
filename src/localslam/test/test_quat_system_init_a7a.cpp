/**
 * LSLAM-QUAT-A7a: quat-native attitude ingress, Modes 0/1/2 init, historical
 * attitude / ω estimation, initial P_qq, reset, and component integration.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <sensor_msgs/msg/imu.hpp>

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"
#include "attitude_representation.hpp"
#include "ekf.hpp"
#include "ekf_quat_attitude.hpp"
#include "ekf_quat_ingress.hpp"
#include "ekf_quat_system_init.hpp"
#include "ekf_quat_visual.hpp"
#include "external_xy_frame.hpp"
#include "localslam_types.hpp"
#include "parameters.hpp"
#include "sensor_conversions.hpp"

using common::quat_align_sign;
using common::quat_conjugate;
using common::quat_exp_map;
using common::quat_identity;
using common::quat_log_map;
using common::quat_multiply;
using common::quat_normalize;
using common::rotation_matrix_body_to_nav;
using common::rotation_matrix_to_quaternion;
using localslam::apply_yaw_home_reference_nav_to_body;
using localslam::construct_initial_quaternion_covariance_nav_to_body;
using localslam::construct_initial_robot_covariance_quat;
using localslam::default_initial_attitude_R_theta;
using localslam::estimate_historical_attitude_quat;
using localslam::euler_rpy_to_nav_to_body_quaternion;
using localslam::imu_to_nav_to_body_quaternion;
using localslam::kQuaternionEstimationReady;
using localslam::nav_velocity_to_body;
using localslam::quaternion_left_perturbation_jacobian;
using localslam::ros_xyzw_to_nav_to_body_quaternion;
using localslam::yaw_from_nav_to_body_quaternion;
using localslam::QuatAttitudeHistorySample;
using localslam::QuatHistoricalAttitudeConfig;

namespace
{

constexpr double kRotTol = 1e-9;
constexpr double kFdAbsTol = 5e-6;
constexpr double kFdRelTol = 5e-5;

double max_abs(const arma::mat & A) { return arma::abs(A).max(); }

double max_abs_diff(const arma::mat & A, const arma::mat & B)
{
  return max_abs(A - B);
}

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
  par.Sigma_position_update_xy = 0.5;
  par.Sigma_cam_uv = 1.0;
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

sensor_msgs::msg::Imu make_imu_rpy_ros(double roll, double pitch, double yaw)
{
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  sensor_msgs::msg::Imu msg;
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  msg.orientation.w = q.w();
  msg.orientation_covariance[0] = 0.0;
  return msg;
}

arma::mat::fixed<3, 3> expected_Rn2r_from_ros_quat(const tf2::Quaternion & q_ros)
{
  const tf2::Matrix3x3 R_F_from_B(q_ros);
  arma::mat::fixed<3, 3> Rn2r;
  constexpr double D[3] = {1.0, -1.0, -1.0};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      Rn2r(r, c) = D[r] * R_F_from_B[c][r] * D[c];
    }
  }
  return Rn2r;
}

}  // namespace

// ---------------------------------------------------------------------------
// Ingress + frames
// ---------------------------------------------------------------------------

TEST(QuatA7aIngress, MatchesEulerPathAwayFromSingularity)
{
  const struct {
    double r, p, y;
  } cases[] = {
    {0, 0, 0},
    {0.3, 0, 0},
    {0, -0.25, 0},
    {0, 0, 0.7},
    {-0.3, 0, 0},
    {0, 0.25, 0},
    {0, 0, -0.7},
    {0.12, -0.34, 0.56},
    {0.35, 0.1, -0.4},
    {0.6, 0.05, 0.2},
  };
  for (const auto & c : cases) {
    auto msg = make_imu_rpy_ros(c.r, c.p, c.y);
    localslam::conversions::AttObs att;
    ASSERT_TRUE(localslam::conversions::imu_to_internal_att(msg, att));
    arma::vec::fixed<4> q_ing;
    ASSERT_TRUE(imu_to_nav_to_body_quaternion(msg, q_ing));
    arma::vec::fixed<4> q_eul;
    ASSERT_TRUE(euler_rpy_to_nav_to_body_quaternion(
      att.roll, att.pitch, att.yaw, q_eul));
    q_ing = quat_align_sign(q_ing, q_eul);
    arma::mat::fixed<3, 3> R_ing, R_eul;
    ASSERT_TRUE(rotation_matrix_body_to_nav(q_ing, R_ing));
    ASSERT_TRUE(rotation_matrix_body_to_nav(q_eul, R_eul));
    EXPECT_LT(max_abs_diff(R_ing, R_eul), 1e-5)
      << "ros rpy=(" << c.r << "," << c.p << "," << c.y << ")";
  }
}

TEST(QuatA7aIngress, IndependentDMapReference)
{
  tf2::Quaternion q;
  q.setRPY(0.2, -0.15, 0.4);
  const auto Rn2r_ref = expected_Rn2r_from_ros_quat(q);
  arma::vec::fixed<4> q_n2b;
  ASSERT_TRUE(ros_xyzw_to_nav_to_body_quaternion(q.x(), q.y(), q.z(), q.w(), q_n2b));
  arma::mat::fixed<3, 3> Rn2r;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q_n2b, Rn2r));
  EXPECT_LT(max_abs_diff(Rn2r, Rn2r_ref), 1e-12);
}

TEST(QuatA7aIngress, NegativeControls)
{
  tf2::Quaternion q;
  q.setRPY(0.1, 0.2, 0.3);
  arma::vec::fixed<4> q_ok;
  ASSERT_TRUE(ros_xyzw_to_nav_to_body_quaternion(q.x(), q.y(), q.z(), q.w(), q_ok));

  // Wrong ordering: treat XYZW as WXYZ
  arma::vec::fixed<4> q_wrong_order;
  ASSERT_TRUE(ros_xyzw_to_nav_to_body_quaternion(q.w(), q.x(), q.y(), q.z(), q_wrong_order));
  arma::mat::fixed<3, 3> R_ok, R_bad;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q_ok, R_ok));
  ASSERT_TRUE(rotation_matrix_body_to_nav(q_wrong_order, R_bad));
  EXPECT_GT(max_abs_diff(R_ok, R_bad), 1e-2);

  // Missing D map: raw body→fixed ≠ Rn2r
  arma::vec::fixed<4> q_ros({q.w(), q.x(), q.y(), q.z()});
  arma::mat::fixed<3, 3> R_FB;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q_ros, R_FB));
  EXPECT_GT(max_abs_diff(R_ok, R_FB), 1e-2);
  EXPECT_GT(max_abs_diff(R_ok, R_FB.t()), 1e-2);
}

TEST(QuatA7aIngress, RejectInvalid)
{
  arma::vec::fixed<4> q;
  EXPECT_FALSE(ros_xyzw_to_nav_to_body_quaternion(0, 0, 0, 0, q));
  EXPECT_FALSE(ros_xyzw_to_nav_to_body_quaternion(
    std::numeric_limits<double>::quiet_NaN(), 0, 0, 1, q));
  sensor_msgs::msg::Imu msg;
  msg.orientation.w = 1.0;
  msg.orientation_covariance[0] = -1.0;
  EXPECT_FALSE(imu_to_nav_to_body_quaternion(msg, q));
}

TEST(QuatA7aIngress, SignEquivalenceAndYawHome)
{
  auto msg = make_imu_rpy_ros(0.1, -0.05, 0.8);
  arma::vec::fixed<4> q;
  ASSERT_TRUE(imu_to_nav_to_body_quaternion(msg, q));
  arma::vec::fixed<4> qn = -q;
  arma::mat::fixed<3, 3> R1, R2;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q, R1));
  ASSERT_TRUE(rotation_matrix_body_to_nav(qn, R2));
  EXPECT_LT(max_abs_diff(R1, R2), 1e-12);

  localslam::conversions::AttObs att;
  ASSERT_TRUE(localslam::conversions::imu_to_internal_att(msg, att));
  double yaw_q = 0.0;
  ASSERT_TRUE(yaw_from_nav_to_body_quaternion(q, yaw_q));
  EXPECT_NEAR(yaw_q, static_cast<double>(att.yaw), 1e-5);

  // Mode-0 measurement path: ψ' = ψ − yaw_at_home with yaw_at_home = att.yaw.
  const double yaw_home = static_cast<double>(att.yaw);
  arma::vec::fixed<4> q_al;
  ASSERT_TRUE(apply_yaw_home_reference_nav_to_body(q, yaw_home, q_al));
  arma::vec::fixed<4> q_e;
  ASSERT_TRUE(euler_rpy_to_nav_to_body_quaternion(
    att.roll, att.pitch, att.yaw - yaw_home, q_e));
  q_al = quat_align_sign(q_al, q_e);
  arma::mat::fixed<3, 3> Ra, Re;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q_al, Ra));
  ASSERT_TRUE(rotation_matrix_body_to_nav(q_e, Re));
  EXPECT_LT(max_abs_diff(Ra, Re), 1e-5);
}

TEST(QuatA7aIngress, NearPitchSingularityVsIndependentDMap)
{
  // Prefer independent D-map over Euler conversion near singularity.
  auto msg = make_imu_rpy_ros(0.2, 1.45, 0.3);
  tf2::Quaternion q;
  q.setRPY(0.2, 1.45, 0.3);
  const auto Rn2r_ref = expected_Rn2r_from_ros_quat(q);
  arma::vec::fixed<4> q_n2b;
  ASSERT_TRUE(imu_to_nav_to_body_quaternion(msg, q_n2b));
  arma::mat::fixed<3, 3> Rn2r;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q_n2b, Rn2r));
  EXPECT_LT(max_abs_diff(Rn2r, Rn2r_ref), 1e-10);
}

// ---------------------------------------------------------------------------
// Initial covariance
// ---------------------------------------------------------------------------

TEST(QuatA7aCov, LeftJacobianFdAndRadialNull)
{
  const auto attitudes = std::vector<arma::vec::fixed<4>>{
    quat_identity(),
    quat_from_euler(0.3, -0.2, 0.5),
    quat_from_euler(0.1, 1.4, -0.2),
    -quat_from_euler(0.4, 0.1, -0.7),
  };
  const arma::mat::fixed<3, 3> R_theta = {{0.02, 0, 0}, {0, 0.03, 0}, {0, 0, 0.05}};

  double max_fd = 0.0;
  double max_rel = 0.0;
  for (const auto & q_raw : attitudes) {
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_normalize(q_raw, q));
    arma::mat::fixed<4, 3> B;
    ASSERT_TRUE(quaternion_left_perturbation_jacobian(q, B));

    const double eps = 1e-7;
    for (int j = 0; j < 3; ++j) {
      arma::vec::fixed<3> dp;
      dp.zeros();
      dp(j) = eps;
      arma::vec::fixed<4> dq_p, dq_m, qp, qm;
      ASSERT_TRUE(quat_exp_map(dp, dq_p));
      ASSERT_TRUE(quat_exp_map(-dp, dq_m));
      ASSERT_TRUE(quat_normalize(quat_multiply(dq_p, q), qp));
      ASSERT_TRUE(quat_normalize(quat_multiply(dq_m, q), qm));
      qp = quat_align_sign(qp, q);
      qm = quat_align_sign(qm, q);
      const arma::vec::fixed<4> col_fd = (qp - qm) / (2.0 * eps);
      const double abs_err = arma::norm(col_fd - B.col(j));
      const double rel =
        abs_err / std::max(1e-12, arma::norm(arma::vec(B.col(j))));
      max_fd = std::max(max_fd, abs_err);
      max_rel = std::max(max_rel, rel);
      EXPECT_LT(abs_err, kFdAbsTol);
      EXPECT_LT(rel, kFdRelTol);
    }

    arma::mat::fixed<4, 4> P_qq;
    ASSERT_TRUE(
      construct_initial_quaternion_covariance_nav_to_body(q, R_theta, P_qq));
    EXPECT_LT(max_abs_diff(P_qq, P_qq.t()), 1e-14);
    EXPECT_LT(arma::norm(P_qq * q), 1e-10);
    arma::vec eigval;
    arma::mat eigvec;
    ASSERT_TRUE(arma::eig_sym(eigval, eigvec, P_qq));
    EXPECT_GE(eigval.min(), -1e-12);
    // Rank ≤ 3
    EXPECT_LT(std::abs(eigval.min()), 1e-8);

    // Dense reference
    const arma::mat::fixed<4, 4> Pref = B * R_theta * B.t();
    EXPECT_LT(max_abs_diff(P_qq, 0.5 * (Pref + Pref.t())), 1e-14);
  }
  std::cout << "LSLAM_QUAT_A7A_PQQ_FD_ABS=" << max_fd
            << " REL=" << max_rel << std::endl;
}

TEST(QuatA7aCov, RobotBlockSemantics)
{
  const auto q = quat_from_euler(0.2, -0.1, 0.4);
  arma::mat::fixed<13, 13> P;
  ASSERT_TRUE(construct_initial_robot_covariance_quat(q, P));
  EXPECT_NEAR(P(4, 4), 0.01, 1e-15);
  EXPECT_NEAR(P(10, 10), 0.0001, 1e-15);
  EXPECT_LT(P(7, 7), 1e-14);
  EXPECT_LT(arma::norm(P.submat(0, 0, 3, 3) * q), 1e-10);
  arma::rowvec qT = q.t();
  EXPECT_LT(arma::norm(qT * P.submat(0, 4, 3, 12)), 1e-12);
}

// ---------------------------------------------------------------------------
// Historical attitude / rates
// ---------------------------------------------------------------------------

TEST(QuatA7aHist, ConstantBodyRateAxes)
{
  const double dt = 0.05;
  const int n = 30;
  const arma::vec::fixed<3> axes[] = {
    {0.4, 0, 0}, {0, -0.3, 0}, {0, 0, 0.5}, {0.2, -0.15, 0.1}};
  QuatHistoricalAttitudeConfig cfg;
  cfg.window_s = 2.0;
  cfg.min_samples = 10;
  cfg.min_coverage_s = 0.4;
  cfg.max_latest_age_s = 0.1;

  for (const auto & omega : axes) {
    arma::vec::fixed<4> q0 = quat_from_euler(0.1, -0.05, 0.2);
    std::vector<QuatAttitudeHistorySample> samples;
    samples.reserve(static_cast<std::size_t>(n));
    const int64_t t0 = 1'000'000'000LL;
    for (int i = 0; i < n; ++i) {
      const double t = i * dt;
      // Integrate q(t+dt)=Exp(-ω dt)⊗q forward from q0 at t=0
      arma::vec::fixed<4> dq;
      ASSERT_TRUE(quat_exp_map(-omega * t, dq));
      arma::vec::fixed<4> qi;
      ASSERT_TRUE(quat_normalize(quat_multiply(dq, q0), qi));
      QuatAttitudeHistorySample s;
      s.time_ns = t0 + static_cast<int64_t>(t * 1e9);
      s.q_n2b = qi;
      samples.push_back(s);
    }
    const int64_t t_end = samples.back().time_ns;
    const auto est = estimate_historical_attitude_quat(samples, t_end, cfg, t_end);
    ASSERT_TRUE(est.ok) << est.reject_reason;
    ASSERT_TRUE(est.used_regression);
    EXPECT_LT(arma::norm(est.omega_body - omega), 5e-3)
      << "omega=" << omega.t() << " got=" << est.omega_body.t();
    arma::mat::fixed<3, 3> R_est, R_true;
    ASSERT_TRUE(rotation_matrix_body_to_nav(est.q_initial, R_est));
    ASSERT_TRUE(rotation_matrix_body_to_nav(samples.back().q_n2b, R_true));
    // At t0=newest, q_initial ≈ q_ref
    EXPECT_LT(max_abs_diff(R_est, R_true), 1e-3);
  }
}

TEST(QuatA7aHist, SignInvarianceAndNegativeControl)
{
  const arma::vec::fixed<3> omega({0.0, 0.0, 0.35});
  const double dt = 0.05;
  const int n = 25;
  // Nontrivial initial attitude so left vs right relatives differ.
  arma::vec::fixed<4> q0 = quat_from_euler(0.25, -0.15, 0.4);
  std::vector<QuatAttitudeHistorySample> samples;
  const int64_t t0 = 2'000'000'000LL;
  for (int i = 0; i < n; ++i) {
    arma::vec::fixed<4> dq;
    ASSERT_TRUE(quat_exp_map(-omega * (i * dt), dq));
    arma::vec::fixed<4> qi;
    ASSERT_TRUE(quat_normalize(quat_multiply(dq, q0), qi));
    if (i % 2 == 1) {
      qi = -qi;
    }
    QuatAttitudeHistorySample s;
    s.time_ns = t0 + static_cast<int64_t>(i * dt * 1e9);
    s.q_n2b = qi;
    samples.push_back(s);
  }
  QuatHistoricalAttitudeConfig cfg;
  cfg.window_s = 2.0;
  cfg.min_samples = 10;
  cfg.min_coverage_s = 0.4;
  const auto est =
    estimate_historical_attitude_quat(samples, samples.back().time_ns, cfg);
  ASSERT_TRUE(est.ok);
  EXPECT_LT(arma::norm(est.omega_body - omega), 5e-3);

  // Negative control: left relative (LS) vs right relative (NAM) differ for
  // nontrivial q0; using the wrong product would reverse recovered ω sign.
  arma::vec::fixed<4> q_ref = samples.back().q_n2b;
  ASSERT_TRUE(quat_normalize(q_ref, q_ref));
  arma::vec::fixed<4> qi = quat_align_sign(samples.front().q_n2b, q_ref);
  arma::vec::fixed<3> phi_left, phi_right;
  ASSERT_TRUE(quat_log_map(quat_multiply(qi, quat_conjugate(q_ref)), phi_left));
  ASSERT_TRUE(quat_log_map(quat_multiply(quat_conjugate(q_ref), qi), phi_right));
  EXPECT_GT(arma::norm(phi_left - phi_right), 1e-3);
}

TEST(QuatA7aHist, StationaryAndFallback)
{
  std::vector<QuatAttitudeHistorySample> samples;
  const auto q = quat_from_euler(0.05, -0.02, 0.1);
  for (int i = 0; i < 5; ++i) {
    QuatAttitudeHistorySample s;
    s.time_ns = 3'000'000'000LL + i * 10'000'000LL;
    s.q_n2b = q;
    samples.push_back(s);
  }
  QuatHistoricalAttitudeConfig cfg;
  cfg.min_samples = 10;
  cfg.min_coverage_s = 0.5;
  const auto est =
    estimate_historical_attitude_quat(samples, samples.back().time_ns, cfg);
  ASSERT_TRUE(est.ok);
  EXPECT_TRUE(est.used_fallback_single);
  EXPECT_LT(arma::norm(est.omega_body), 1e-12);
}

// ---------------------------------------------------------------------------
// Modes 0 / 1 / 2
// ---------------------------------------------------------------------------

TEST(QuatA7aMode0, MatchesEulerPhysicalAttitudeAndHomeYaw)
{
  parameters par = make_par();
  par.Robot_init_roll = 0.05;
  par.Robot_init_pitch = -0.03;
  par.Robot_init_yaw = 0.1;
  DATA dat = make_att(0.2, -0.1, 1.25, 1000);

  EKF ekf_e(par);
  ekf_e.system_init(dat);
  ASSERT_TRUE(ekf_e.get_ekf_initialized_state());
  arma::vec::fixed<13> xe;
  arma::mat::fixed<13, 13> Pe;
  ekf_e.copy_robot_state_and_cov(xe, Pe);

  EKF ekf_q(par);
  ASSERT_TRUE(ekf_q.test_system_init_quat_mode0(dat));
  arma::vec::fixed<13> xq;
  arma::mat::fixed<13, 13> Pq;
  ekf_q.copy_robot_state_and_cov(xq, Pq);

  EXPECT_NEAR(ekf_q.get_yaw_at_home(), ekf_e.get_yaw_at_home(), 1e-6);
  EXPECT_FALSE(ekf_q.uses_c1_attitude_measurements());
  EXPECT_NEAR(arma::norm(arma::vec(xq.subvec(0, 3))), 1.0, 1e-12);

  arma::mat::fixed<3, 3> Rq, Re;
  ASSERT_TRUE(rotation_matrix_body_to_nav(xq.subvec(0, 3), Rq));
  Re = euler_Rn2r(xe(1), xe(2), xe(3));
  EXPECT_LT(max_abs_diff(Rq, Re), 1e-12);
  EXPECT_NEAR(xq(7), xe(7), 1e-15);
  EXPECT_NEAR(xq(10), xe(10), 1e-15);
  EXPECT_NEAR(Pq(4, 4), Pe(4, 4), 1e-15);
  EXPECT_NEAR(Pq(10, 10), Pe(10, 10), 1e-15);
  EXPECT_LT(arma::norm(Pq.submat(0, 0, 3, 3) * xq.subvec(0, 3)), 1e-10);
}

TEST(QuatA7aMode1, C1AttitudeAndBodyVelocity)
{
  parameters par = make_par();
  const double phi = 0.11, theta = -0.07, psi = 1.35;
  const double east = 1.5, north = -0.8;
  DATA dat = make_att(0, 0, 0, 2000);

  EKF ekf_e(par);
  ekf_e.system_init_c1_orientation(dat, phi, theta, psi, east, north);
  arma::vec::fixed<13> xe;
  arma::mat::fixed<13, 13> Pe;
  ekf_e.copy_robot_state_and_cov(xe, Pe);

  arma::vec::fixed<4> q;
  ASSERT_TRUE(euler_rpy_to_nav_to_body_quaternion(phi, theta, psi, q));
  EKF ekf_q(par);
  ASSERT_TRUE(ekf_q.test_system_init_quat_c1(dat, q, east, north));
  arma::vec::fixed<13> xq;
  arma::mat::fixed<13, 13> Pq;
  ekf_q.copy_robot_state_and_cov(xq, Pq);

  EXPECT_TRUE(ekf_q.uses_c1_attitude_measurements());
  EXPECT_DOUBLE_EQ(ekf_q.get_yaw_at_home(), 0.0);
  arma::mat::fixed<3, 3> Rq;
  ASSERT_TRUE(rotation_matrix_body_to_nav(xq.subvec(0, 3), Rq));
  EXPECT_LT(max_abs_diff(Rq, euler_Rn2r(phi, theta, psi)), 1e-12);
  EXPECT_NEAR(xq(10), xe(10), 1e-12);
  EXPECT_NEAR(xq(11), xe(11), 1e-12);
  EXPECT_NEAR(xq(12), xe(12), 1e-12);

  // Explicit v_body = R(q) v_nav
  double lx = 0, ly = 0;
  localslam::external_n_to_internal_l(east, north, lx, ly);
  arma::vec::fixed<3> vb;
  ASSERT_TRUE(nav_velocity_to_body(q, lx, ly, 0.0, vb));
  EXPECT_LT(arma::norm(xq.subvec(10, 12) - vb), 1e-12);
}

TEST(QuatA7aMode2, ExternalXyNormalizeAfterAiding)
{
  parameters par = make_par();
  const auto q = quat_from_euler(0.05, -0.02, 0.3);
  DATA dat = make_att(0.05, -0.02, 0.3, 3000);
  EKF ekf(par);
  ASSERT_TRUE(ekf.test_system_init_quat_c1(dat, q, 0.5, -0.2));
  ekf.seed_position_xy_variance(1.0);
  ekf.set_external_xy_aiding_active(true);
  ASSERT_TRUE(ekf.set_external_xy_origin_at_t0(10.0, -4.0));

  POS_XY z{};
  z.x = 0.2;
  z.y = -0.1;
  ASSERT_TRUE(ekf.Position_xy_update(z));

  arma::vec::fixed<13> x;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x, P);
  EXPECT_NEAR(arma::norm(arma::vec(x.subvec(0, 3))), 1.0, 1e-12);
  EXPECT_TRUE(x.is_finite());
  EXPECT_TRUE(P.is_finite());
  EXPECT_LT(arma::norm(P.submat(0, 0, 3, 3) * x.subvec(0, 3)), 1e-8);
}

TEST(QuatA7aReset, ReinitClearsStaleAttitudeAndRefs)
{
  parameters par = make_par();
  DATA dat1 = make_att(0.1, 0.0, 0.9, 1000);
  EKF ekf(par);
  ASSERT_TRUE(ekf.test_system_init_quat_mode0(dat1));
  EXPECT_NEAR(ekf.get_yaw_at_home(), 0.9, 1e-6);

  DATA dat2 = make_att(-0.05, 0.02, -0.4, 2000);
  par.Robot_init_yaw = 0.25;
  // Re-init on same session (Quaternion locked)
  ASSERT_TRUE(ekf.test_system_init_quat_mode0(dat2));
  EXPECT_NEAR(ekf.get_yaw_at_home(), -0.4, 1e-6);
  arma::vec::fixed<13> x;
  arma::mat::fixed<13, 13> P;
  ekf.copy_robot_state_and_cov(x, P);
  arma::mat::fixed<3, 3> R;
  ASSERT_TRUE(rotation_matrix_body_to_nav(x.subvec(0, 3), R));
  // Still Robot_init from first par copy — EKF owns its PAR from ctor.
  // Mode0 uses ekf's PAR Robot_init_*; yaw home updated from dat2.
  EXPECT_FALSE(ekf.uses_c1_attitude_measurements());
  EXPECT_FALSE(ekf.external_xy_aiding_active());
  EXPECT_FALSE(ekf.altitude_home_ready());
}

// ---------------------------------------------------------------------------
// Component integration
// ---------------------------------------------------------------------------

TEST(QuatA7aIntegration, InitPredictAttAuxFeatVisual)
{
  parameters par = make_par();
  par.Altitude_update = true;
  par.Sigma_alt_update = 0.5;
  const auto q = quat_from_euler(0.08, -0.04, 0.15);
  DATA dat = make_att(0.08, -0.04, 0.15, 5000);
  EKF ekf(par);
  ASSERT_TRUE(ekf.test_system_init_quat_c1(dat, q, 0.0, 0.0));

  // Seed rates for nontrivial predict
  arma::vec::fixed<13> x0;
  arma::mat::fixed<13, 13> P0;
  ekf.copy_robot_state_and_cov(x0, P0);
  x0(4) = 0.05;
  x0(5) = -0.02;
  x0(6) = 0.01;
  P0(4, 4) = P0(5, 5) = P0(6, 6) = 0.01;
  ekf.test_assign_robot_state(x0, P0);

  ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_prediction(0.02));

  arma::vec::fixed<4> dq;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({-0.03, 0.01, 0.02}), dq));
  arma::vec x1;
  arma::mat P1;
  ekf.test_copy_full_state(x1, P1);
  const auto q_meas =
    quat_multiply(dq, arma::vec::fixed<4>(x1.subvec(0, 3)));
  ASSERT_TRUE(ekf.test_invoke_quat_nav_to_body_attitude_update_from_quat(q_meas));

  ALT alt{};
  alt.altitude = 2.0;
  alt.time = 5001;
  ASSERT_TRUE(ekf.test_invoke_altitude_update(alt));

  CAM cam{};
  cam.cc[0] = 320;
  cam.cc[1] = 240;
  cam.fc[0] = 500;
  cam.fc[1] = 500;
  cam.alpha_c = 0;
  static double dist[5] = {0, 0, 0, 0, 0};
  cam.distortions = dist;
  arma::mat::fixed<3, 3> Rr2c = arma::eye(3, 3);
  arma::vec::fixed<3> t_c2r = {0, 0, 0};
  ekf.test_set_camera_extrinsics(Rr2c, t_c2r, cam);
  ASSERT_TRUE(ekf.test_augment_horizontal_landmark(cv::Point2d(320, 240), 40.0, 0.5));

  arma::vec xf;
  arma::mat Pf;
  ekf.test_copy_full_state(xf, Pf);
  ASSERT_EQ(xf.n_elem, 16u);
  arma::vec::fixed<2> h;
  ASSERT_TRUE(localslam::project_landmark_uv_quat(
    xf.subvec(13, 15), xf, cam, Rr2c, t_c2r, h));
  ekf.test_seed_matched_xyz_feature(
    xf.subvec(13, 15), cv::Point2f(h(0), h(1)),
    cv::Point2f(h(0) + 0.3, h(1) - 0.2));
  ekf.test_invoke_visual_feats_wo_val();

  ekf.test_copy_full_state(xf, Pf);
  EXPECT_TRUE(xf.is_finite());
  EXPECT_TRUE(Pf.is_finite());
  EXPECT_NEAR(arma::norm(arma::vec(xf.subvec(0, 3))), 1.0, 1e-10);
  EXPECT_LT(arma::norm(Pf.submat(0, 0, 3, 3) * xf.subvec(0, 3)), 1e-6);
}

TEST(QuatA7aGate, OpenAllowsQuaternionConfig)
{
  EXPECT_TRUE(kQuaternionEstimationReady);
  parameters par = make_par();
  par.Attitude_representation = "quaternion";
  EXPECT_NO_THROW(
    localslam::validate_attitude_representation_configuration(par));
}
