/**
 * LSLAM-QUAT-A2: quaternion convention vs LocalSLAM Euler DCM, sensor D map,
 * camera extrinsic composition, and right-multiply body increments.
 *
 * SUPERSESSION (LSLAM-QUAT-A3 / user review): LocalSLAM stores a navigation-to-
 * body quaternion. Empirically R(q)=common::rotation_matrix_body_to_nav(q)
 * equals Euler_to_Ra2b = production Rn2r; Rr2n = R(q).t(). Generic common math
 * remains frame-agnostic; only LocalSLAM's physical interpretation changed.
 * Prediction uses left composition Exp(-ω Δt)⊗q (see test_quat_prediction_a3).
 */

#include <cmath>
#include <iostream>

#include <gtest/gtest.h>

#include "../../common/Transforms/Euler_to_Ra2b.hpp"
#include "../../common/Transforms/Ra2b_TO_Quat_a2b.hpp"
#include "../../common/Transforms/quaternion_math.hpp"

using common::quat_align_sign;
using common::quat_exp_map;
using common::quat_multiply;
using common::rotation_matrix_body_to_nav;
using common::rotation_matrix_to_quaternion;

namespace
{

constexpr double kRotTol = 1e-10;

arma::mat::fixed<3, 3> euler_to_mat(double roll, double pitch, double yaw)
{
  double Ra2b[9];
  Euler_to_Ra2b_colum_major(roll, pitch, yaw, Ra2b);
  return arma::mat::fixed<3, 3>(Ra2b);
}

double max_abs_diff(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

}  // namespace

TEST(QuatFrameCompat, IdentityAndPrincipalAxes)
{
  arma::mat::fixed<3, 3> R_e = euler_to_mat(0, 0, 0);
  arma::mat::fixed<3, 3> R_q;
  ASSERT_TRUE(rotation_matrix_body_to_nav(common::quat_identity(), R_q));
  EXPECT_LT(max_abs_diff(R_e, R_q), kRotTol);

  const double a = M_PI / 2.0;
  const struct {
    double r, p, y;
  } axes[] = {{a, 0, 0}, {-a, 0, 0}, {0, a, 0}, {0, -a, 0}, {0, 0, a}, {0, 0, -a}};

  for (const auto & e : axes) {
    R_e = euler_to_mat(e.r, e.p, e.y);
    arma::vec::fixed<4> q_from_e;
    // Shepperd on the mathematical Euler_to_Ra2b matrix (classic body→nav form).
    ASSERT_TRUE(rotation_matrix_to_quaternion(R_e, q_from_e));
    ASSERT_TRUE(rotation_matrix_body_to_nav(q_from_e, R_q));
    EXPECT_LT(max_abs_diff(R_e, R_q), kRotTol)
      << "rpy=(" << e.r << "," << e.p << "," << e.y << ")";
  }
}

TEST(QuatFrameCompat, CombinedAndVehicleAttitudes)
{
  const struct {
    const char * name;
    double r, p, y;
  } cases[] = {
    {"multirotor_hover_yaw", 0.05, -0.03, 1.2},
    {"multirotor_bank", 0.35, 0.1, -0.4},
    {"fixed_wing_bank", 0.6, 0.05, 0.2},
    {"fixed_wing_climb", 0.1, 0.25, -0.5},
    {"near_pitch_singularity", 0.2, 1.45, 0.3},
    {"combined_rpy", 0.4, -0.3, 0.7},
  };

  double max_err_direct = 0.0;
  double max_legacy_vs_M = 0.0;
  double max_legacy_vs_Rr2n = 0.0;
  for (const auto & c : cases) {
    const arma::mat::fixed<3, 3> M = euler_to_mat(c.r, c.p, c.y);
    // Production naming (ekf_prediction / A4):
    //   Rn2r := Euler_to_Ra2b(...);  Rr2n := Rn2r.t();
    //   p += Rr2n * v_b;  visual uses Rn2r for nav→robot paths.
    arma::mat::fixed<3, 3> Rn2r = M;
    const arma::mat::fixed<3, 3> Rr2n = M.t();

    arma::vec::fixed<4> q_M;
    ASSERT_TRUE(rotation_matrix_to_quaternion(M, q_M));
    arma::mat::fixed<3, 3> R_q;
    ASSERT_TRUE(rotation_matrix_body_to_nav(q_M, R_q));
    const double e_direct = max_abs_diff(R_q, M);
    max_err_direct = std::max(max_err_direct, e_direct);
    EXPECT_LT(e_direct, kRotTol) << c.name;

    // Inverse of the mathematical body→nav matrix.
    EXPECT_LT(max_abs_diff(R_q.t(), Rr2n), kRotTol) << c.name;

    arma::mat::fixed<3, 3> R_neg;
    ASSERT_TRUE(rotation_matrix_body_to_nav(-q_M, R_neg));
    EXPECT_LT(max_abs_diff(R_q, R_neg), kRotTol) << c.name;

    // Legacy DCM→quat (comment claims R_n_to_b). Empirically the formula is
    // the standard map for the matrix passed in — same as Shepperd on M.
    arma::vec::fixed<4> q_legacy;
    Ra2b_TO_Quat_a2b_arma(Rn2r, q_legacy);
    arma::mat::fixed<3, 3> R_legacy;
    ASSERT_TRUE(rotation_matrix_body_to_nav(q_legacy, R_legacy));
    max_legacy_vs_M = std::max(max_legacy_vs_M, max_abs_diff(R_legacy, M));
    max_legacy_vs_Rr2n =
      std::max(max_legacy_vs_Rr2n, max_abs_diff(R_legacy, Rr2n));
    EXPECT_LT(max_abs_diff(R_legacy, M), 1e-9) << c.name;
    EXPECT_TRUE(arma::approx_equal(
      quat_align_sign(q_legacy, q_M), q_M, "absdiff", 1e-9))
      << c.name;
  }

  std::cout << "LSLAM_QUAT_A2_EULER_VS_Q_MAX_ERR=" << max_err_direct
            << " LEGACY_VS_M=" << max_legacy_vs_M
            << " LEGACY_VS_RR2N=" << max_legacy_vs_Rr2n << std::endl;

  // Accepted (A3): q represents nav→body with R(q)=M=Rn2r; kinematics use
  // Rr2n=M.t(); prediction q⁺=normalize(Exp(-ωΔt)⊗q). Common math unchanged.
}

TEST(QuatFrameCompat, SensorDMapBoundary)
{
  // Mirror localslam::conversions::ros_rpy_to_internal /
  // ros_body_linear_to_internal (sensor_conversions.hpp) without ROS headers:
  //   RPY: roll unchanged; pitch/yaw negated.
  //   Body linear: (vx, vy, vz)_ros → (vx, -vy, -vz)_internal.
  const auto ros_rpy_to_internal = [](
    double roll, double pitch, double yaw,
    double & i_roll, double & i_pitch, double & i_yaw) {
    i_roll = roll;
    i_pitch = -pitch;
    i_yaw = -yaw;
  };
  const auto ros_body_linear_to_internal = [](
    double vx, double vy, double vz, double & ix, double & iy, double & iz) {
    ix = vx;
    iy = -vy;
    iz = -vz;
  };

  double ir, ip, iy;
  ros_rpy_to_internal(0.1, 0.2, 0.3, ir, ip, iy);
  EXPECT_NEAR(ir, 0.1, 1e-15);
  EXPECT_NEAR(ip, -0.2, 1e-15);
  EXPECT_NEAR(iy, -0.3, 1e-15);

  double ix, iyv, iz;
  ros_body_linear_to_internal(1, 2, 3, ix, iyv, iz);
  EXPECT_NEAR(ix, 1.0, 1e-15);
  EXPECT_NEAR(iyv, -2.0, 1e-15);
  EXPECT_NEAR(iz, -3.0, 1e-15);

  // D is a sensor/publish boundary only. Common quaternion math stays in the
  // internal estimator frame; do not bake D into common::quaternion_math.
  const arma::mat::fixed<3, 3> R_ros = euler_to_mat(0.1, 0.2, 0.3);
  const arma::mat::fixed<3, 3> R_int = euler_to_mat(ir, ip, iy);
  EXPECT_GT(max_abs_diff(R_ros, R_int), 0.05);
}

TEST(QuatFrameCompat, CameraExtrinsicCompositionUnchanged)
{
  // Representative Mono_cam_2_robot extrinsic (defaults) composed with vehicle R.
  // This slice does not change extrinsics; verify R_n2c = R_r2c * Rn2r pattern
  // still composes orthogonally with quaternion-derived Rn2r (= Euler M).
  const double cam_r = 0.10;
  const double cam_p = 0.0;
  const double cam_y = 1.5707963268;
  const arma::mat::fixed<3, 3> Rr2c = euler_to_mat(cam_r, cam_p, cam_y);

  const double vr = 0.2, vp = -0.1, vy = 0.5;
  const arma::mat::fixed<3, 3> Rn2r = euler_to_mat(vr, vp, vy);
  const arma::mat::fixed<3, 3> Rn2c = Rr2c * Rn2r;

  arma::vec::fixed<4> q;
  ASSERT_TRUE(rotation_matrix_to_quaternion(Rn2r, q));
  arma::mat::fixed<3, 3> R_q;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q, R_q));
  EXPECT_LT(max_abs_diff(Rr2c * R_q, Rn2c), kRotTol);
  EXPECT_NEAR(arma::det(Rn2c), 1.0, 1e-10);
}

TEST(QuatFrameCompat, RightMultiplyBodyIncrements)
{
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.3, -0.15, 0.8}), q0));
  const arma::vec::fixed<3> omega_dt({0.02, -0.01, 0.03});
  arma::vec::fixed<4> dq;
  ASSERT_TRUE(quat_exp_map(omega_dt, dq));
  const auto q1 = quat_multiply(q0, dq);  // right composition

  arma::mat::fixed<3, 3> R0, Rd, R1;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q0, R0));
  ASSERT_TRUE(rotation_matrix_body_to_nav(dq, Rd));
  ASSERT_TRUE(rotation_matrix_body_to_nav(q1, R1));
  EXPECT_LT(max_abs_diff(R1, R0 * Rd), kRotTol);

  // Left multiply would yield Rd * R0 — verify they differ for nontrivial q0.
  const auto q_left = quat_multiply(dq, q0);
  arma::mat::fixed<3, 3> R_left;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q_left, R_left));
  EXPECT_GT(max_abs_diff(R_left, R1), 1e-4);
}
