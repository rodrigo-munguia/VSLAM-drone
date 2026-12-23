/**
 * NAM-A2a.6c: NavigationState + P → nav_msgs/Odometry.
 * Finite-difference verification of the pose/twist Jacobians, PSD checks,
 * body-frame velocity and closed-form known answers.
 */

#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>

#include <gtest/gtest.h>

#include "ahrs_compatibility.hpp"
#include "nam_ros_conversions.hpp"
#include "nam_ros_output.hpp"
#include "quaternion_math.hpp"

using nam::NavigationState;
using nam::NamOutputFrames;

namespace
{

arma::vec::fixed<4> unit_quat(double yaw, double pitch, double roll)
{
  arma::vec::fixed<4> q;
  EXPECT_TRUE(nam::quaternion_from_ros_rpy(roll, pitch, yaw, q));
  return q;
}

}  // namespace

namespace
{

NavigationState make_state(
  const arma::vec::fixed<4> & q, const arma::vec::fixed<3> & w,
  const arma::vec::fixed<3> & p, const arma::vec::fixed<3> & v)
{
  NavigationState s;
  s.set_quaternion(q);
  s.set_omega_body(w);
  s.set_position_world(p);
  s.set_velocity_world(v);
  return s;
}

// Deterministic SPD 13x13 with decent conditioning.
arma::mat make_spd(unsigned seed, double scale = 0.1)
{
  std::mt19937 gen(seed);
  std::normal_distribution<double> nd(0.0, 1.0);
  arma::mat M(13, 13);
  for (auto & x : M) {
    x = nd(gen);
  }
  return scale * (M * M.t()) + 1e-3 * arma::eye(13, 13);
}

// World-frame rotation increment ε with q' = Exp(ε) ⊗ q0_unit (q' normalized).
arma::vec::fixed<3> world_rotation_increment(
  const arma::vec::fixed<4> & q_new_raw, const arma::vec::fixed<4> & q0_raw)
{
  arma::vec::fixed<4> qn, q0;
  EXPECT_TRUE(nam::quat_normalize(q_new_raw, qn));
  EXPECT_TRUE(nam::quat_normalize(q0_raw, q0));
  qn = nam::quat_align_sign(qn, q0);
  arma::vec::fixed<3> eps;
  EXPECT_TRUE(
    nam::quat_log_map(nam::quat_multiply(qn, nam::quat_conjugate(q0)), eps));
  return eps;
}

arma::vec::fixed<3> body_velocity(const arma::vec & x)
{
  const NavigationState s(x);
  arma::vec::fixed<3> vb;
  EXPECT_TRUE(nam::body_velocity_from_state(s, vb));
  return vb;
}

}  // namespace

TEST(NamRosOutput, KnownAnswerIdentityAndYaw)
{
  const arma::mat P = arma::eye(13, 13) * 0.01;
  NamOutputFrames frames{"odom", "base_link"};
  nav_msgs::msg::Odometry o;

  // Identity attitude: v_B == v_W.
  NavigationState s = make_state(
    nam::quat_identity(), arma::vec::fixed<3>({0.1, -0.2, 0.3}),
    arma::vec::fixed<3>({1, 2, 3}), arma::vec::fixed<3>({1.0, 2.0, 3.0}));
  ASSERT_TRUE(nam::navigation_state_to_odometry(s, P, 12345678901LL, frames, o));
  EXPECT_EQ(o.header.frame_id, "odom");
  EXPECT_EQ(o.child_frame_id, "base_link");
  EXPECT_EQ(o.header.stamp.sec, 12);
  EXPECT_EQ(o.header.stamp.nanosec, 345678901u);
  EXPECT_DOUBLE_EQ(o.pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(o.pose.pose.position.z, 3.0);
  EXPECT_DOUBLE_EQ(o.pose.pose.orientation.w, 1.0);
  EXPECT_DOUBLE_EQ(o.pose.pose.orientation.x, 0.0);
  EXPECT_DOUBLE_EQ(o.twist.twist.linear.y, 2.0);
  EXPECT_DOUBLE_EQ(o.twist.twist.angular.x, 0.1);  // omega is already body
  EXPECT_DOUBLE_EQ(o.twist.twist.angular.y, -0.2);

  // Yaw +90 deg: body x points along world +y, so v_W=(0,1,0) → v_B=(1,0,0).
  const double h = std::sqrt(0.5);
  s = make_state(
    arma::vec::fixed<4>({h, 0, 0, h}), arma::vec::fixed<3>({0, 0, 0}),
    arma::vec::fixed<3>({0, 0, 0}), arma::vec::fixed<3>({0, 1, 0}));
  ASSERT_TRUE(nam::navigation_state_to_odometry(s, P, 0, frames, o));
  EXPECT_NEAR(o.twist.twist.linear.x, 1.0, 1e-15);
  EXPECT_NEAR(o.twist.twist.linear.y, 0.0, 1e-15);
  EXPECT_NEAR(o.twist.twist.linear.z, 0.0, 1e-15);
  // ROS XYZW mapping from WXYZ [h,0,0,h].
  EXPECT_NEAR(o.pose.pose.orientation.z, h, 1e-15);
  EXPECT_NEAR(o.pose.pose.orientation.w, h, 1e-15);
}

TEST(NamRosOutput, BodyVelocityIsRotatedTranspose)
{
  std::mt19937 gen(7);
  std::normal_distribution<double> nd(0.0, 1.0);
  double max_err = 0.0;
  for (int k = 0; k < 50; ++k) {
    arma::vec::fixed<4> q({nd(gen), nd(gen), nd(gen), nd(gen)});
    arma::vec::fixed<4> qn;
    ASSERT_TRUE(nam::quat_normalize(q, qn));
    const arma::vec::fixed<3> v({nd(gen), nd(gen), nd(gen)});
    NavigationState s = make_state(
      qn, arma::vec::fixed<3>({0, 0, 0}), arma::vec::fixed<3>({0, 0, 0}), v);
    arma::vec::fixed<3> vb;
    ASSERT_TRUE(nam::body_velocity_from_state(s, vb));
    // Round trip: R v_B must give v_W back; norm preserved.
    arma::mat::fixed<3, 3> R;
    ASSERT_TRUE(nam::rotation_matrix_WB(qn, R));
    max_err = std::max(max_err, arma::norm(R * vb - v));
    max_err = std::max(max_err, std::abs(arma::norm(vb) - arma::norm(v)));
  }
  EXPECT_LT(max_err, 1e-14);
  std::cout << "NAM_A2A6C_OUTPUT_BODYVEL_ROUNDTRIP_MAXERR=" << max_err << std::endl;
}

TEST(NamRosOutput, PoseJacobianMatchesFiniteDifference)
{
  std::mt19937 gen(11);
  std::normal_distribution<double> nd(0.0, 1.0);
  double max_err = 0.0;
  for (int k = 0; k < 20; ++k) {
    arma::vec x(13);
    for (auto & e : x) {
      e = nd(gen);
    }
    // Deliberately non-unit quaternion norm for half of the cases.
    const double scale = (k % 2 == 0) ? 1.0 : 1.3;
    arma::vec::fixed<4> qraw({x(0), x(1), x(2), x(3)});
    qraw = qraw / arma::norm(qraw) * scale;
    x.subvec(0, 3) = qraw;
    const NavigationState s(x);

    arma::mat::fixed<6, 13> J;
    ASSERT_TRUE(nam::odometry_pose_jacobian(s, J));

    const arma::vec::fixed<4> q0 = s.quaternion();
    arma::mat J_fd(6, 13, arma::fill::zeros);
    const double h = 1e-6;
    for (int j = 0; j < 13; ++j) {
      arma::vec xp = x, xm = x;
      xp(j) += h;
      xm(j) -= h;
      arma::vec::fixed<3> ep, em;
      const NavigationState sp(xp), sm(xm);
      // position rows
      for (int i = 0; i < 3; ++i) {
        J_fd(i, j) = (sp.position_world()(i) - sm.position_world()(i)) / (2 * h);
      }
      ep = world_rotation_increment(sp.quaternion(), q0);
      em = world_rotation_increment(sm.quaternion(), q0);
      for (int i = 0; i < 3; ++i) {
        J_fd(3 + i, j) = (ep(i) - em(i)) / (2 * h);
      }
    }
    max_err = std::max(max_err, arma::abs(arma::mat(J) - J_fd).max());
  }
  EXPECT_LT(max_err, 5e-8);
  std::cout << "NAM_A2A6C_OUTPUT_POSE_JAC_FD_MAXERR=" << max_err << std::endl;
}

TEST(NamRosOutput, TwistJacobianMatchesFiniteDifference)
{
  std::mt19937 gen(13);
  std::normal_distribution<double> nd(0.0, 1.0);
  double max_err = 0.0;
  for (int k = 0; k < 20; ++k) {
    arma::vec x(13);
    for (auto & e : x) {
      e = nd(gen);
    }
    arma::vec::fixed<4> qraw({x(0), x(1), x(2), x(3)});
    qraw = qraw / arma::norm(qraw) * ((k % 2 == 0) ? 1.0 : 0.8);
    x.subvec(0, 3) = qraw;
    const NavigationState s(x);

    arma::mat::fixed<6, 13> J;
    ASSERT_TRUE(nam::odometry_twist_jacobian(s, J));

    arma::mat J_fd(6, 13, arma::fill::zeros);
    const double h = 1e-6;
    for (int j = 0; j < 13; ++j) {
      arma::vec xp = x, xm = x;
      xp(j) += h;
      xm(j) -= h;
      const arma::vec::fixed<3> vp = body_velocity(xp), vm = body_velocity(xm);
      for (int i = 0; i < 3; ++i) {
        J_fd(i, j) = (vp(i) - vm(i)) / (2 * h);
      }
      const NavigationState sp(xp), sm(xm);
      for (int i = 0; i < 3; ++i) {
        J_fd(3 + i, j) = (sp.omega_body()(i) - sm.omega_body()(i)) / (2 * h);
      }
    }
    max_err = std::max(max_err, arma::abs(arma::mat(J) - J_fd).max());
  }
  EXPECT_LT(max_err, 5e-8);
  std::cout << "NAM_A2A6C_OUTPUT_TWIST_JAC_FD_MAXERR=" << max_err << std::endl;
}

TEST(NamRosOutput, LocalAngleCovarianceMapsToWorldRotationCovariance)
{
  // P_qq = B Σ_B Bᵀ for a body-local covariance Σ_B at a unit q.
  const auto q = unit_quat(0.9, -0.3, 0.4);
  arma::mat::fixed<4, 3> Jexp;
  ASSERT_TRUE(nam::quat_exp_map_jacobian(arma::vec::fixed<3>({0, 0, 0}), Jexp));
  const arma::mat::fixed<4, 3> B = nam::quat_left_multiply_matrix(q) * Jexp;
  const arma::mat::fixed<3, 3> Sigma_B = arma::diagmat(arma::vec::fixed<3>({0.01, 0.04, 0.09}));
  arma::mat P(13, 13, arma::fill::zeros);
  P.submat(0, 0, 3, 3) = B * Sigma_B * B.t();
  P.submat(7, 7, 9, 9) = arma::eye(3, 3) * 0.5;

  NavigationState s = make_state(
    q, arma::vec::fixed<3>({0, 0, 0}), arma::vec::fixed<3>({0, 0, 0}),
    arma::vec::fixed<3>({0, 0, 0}));
  nav_msgs::msg::Odometry o;
  ASSERT_TRUE(nam::navigation_state_to_odometry(s, P, 1000, NamOutputFrames{}, o));

  arma::mat::fixed<3, 3> R;
  ASSERT_TRUE(nam::rotation_matrix_WB(q, R));
  const arma::mat::fixed<3, 3> expect_W = R * Sigma_B * R.t();
  double err = 0.0;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      err = std::max(err, std::abs(o.pose.covariance[6 * (3 + r) + (3 + c)] - expect_W(r, c)));
    }
  }
  // Position block carries P_pp, no rotation coupling.
  EXPECT_NEAR(o.pose.covariance[0], 0.5, 1e-15);
  EXPECT_NEAR(o.pose.covariance[3], 0.0, 1e-15);
  EXPECT_LT(err, 1e-13);
  std::cout << "NAM_A2A6C_OUTPUT_ROT_COV_KNOWN_MAXERR=" << err << std::endl;

  // Identity attitude with isotropic σ² → rotation cov = σ² I exactly.
  const double sig2 = 0.0025;
  arma::mat P2(13, 13, arma::fill::zeros);
  P2.submat(0, 0, 3, 3) = 0.25 * sig2 * arma::diagmat(arma::vec({0, 1, 1, 1}));
  s = make_state(
    nam::quat_identity(), arma::vec::fixed<3>({0, 0, 0}),
    arma::vec::fixed<3>({0, 0, 0}), arma::vec::fixed<3>({0, 0, 0}));
  ASSERT_TRUE(nam::navigation_state_to_odometry(s, P2, 0, NamOutputFrames{}, o));
  EXPECT_NEAR(o.pose.covariance[6 * 3 + 3], sig2, 1e-15);
  EXPECT_NEAR(o.pose.covariance[6 * 4 + 4], sig2, 1e-15);
  EXPECT_NEAR(o.pose.covariance[6 * 5 + 5], sig2, 1e-15);
  EXPECT_NEAR(o.pose.covariance[6 * 3 + 4], 0.0, 1e-18);
}

TEST(NamRosOutput, TwistCovarianceKnownAnswer)
{
  // Yaw +90 deg, no attitude uncertainty: Σ_vB = Rᵀ Σ_vW R → diag(4,1,9).
  const double h = std::sqrt(0.5);
  const arma::vec::fixed<4> q({h, 0, 0, h});
  arma::mat P(13, 13, arma::fill::zeros);
  P(10, 10) = 1.0;
  P(11, 11) = 4.0;
  P(12, 12) = 9.0;
  P(4, 4) = 0.2;
  P(5, 5) = 0.3;
  P(6, 6) = 0.4;
  NavigationState s = make_state(
    q, arma::vec::fixed<3>({0, 0, 0}), arma::vec::fixed<3>({0, 0, 0}),
    arma::vec::fixed<3>({0, 0, 0}));
  nav_msgs::msg::Odometry o;
  ASSERT_TRUE(nam::navigation_state_to_odometry(s, P, 0, NamOutputFrames{}, o));
  EXPECT_NEAR(o.twist.covariance[0], 4.0, 1e-14);
  EXPECT_NEAR(o.twist.covariance[7], 1.0, 1e-14);
  EXPECT_NEAR(o.twist.covariance[14], 9.0, 1e-14);
  EXPECT_NEAR(o.twist.covariance[6 * 3 + 3], 0.2, 1e-15);
  EXPECT_NEAR(o.twist.covariance[6 * 4 + 4], 0.3, 1e-15);
  EXPECT_NEAR(o.twist.covariance[6 * 5 + 5], 0.4, 1e-15);

  // With velocity and attitude uncertainty, attitude → v_B coupling appears:
  // identity q, v_W = (0, 1, 0): ∂v_B/∂δθ_B = [v_B]× ; Σ_θ = σ² I gives
  // Σ_vB(0,0) = σ² · v_y² (δθ_z moves vx) + δθ… check via the closed form.
  const double sig2 = 0.01;
  arma::mat P2(13, 13, arma::fill::zeros);
  P2.submat(0, 0, 3, 3) = 0.25 * sig2 * arma::diagmat(arma::vec({0, 1, 1, 1}));
  s = make_state(
    nam::quat_identity(), arma::vec::fixed<3>({0, 0, 0}),
    arma::vec::fixed<3>({0, 0, 0}), arma::vec::fixed<3>({0, 1, 0}));
  ASSERT_TRUE(nam::navigation_state_to_odometry(s, P2, 0, NamOutputFrames{}, o));
  // [v]× with v=(0,1,0) = [[0,0,1],[0,0,0],[-1,0,0]] → Σ = σ²·diag(1,0,1).
  EXPECT_NEAR(o.twist.covariance[0], sig2, 1e-15);
  EXPECT_NEAR(o.twist.covariance[7], 0.0, 1e-18);
  EXPECT_NEAR(o.twist.covariance[14], sig2, 1e-15);
}

TEST(NamRosOutput, CovariancesSymmetricPsd)
{
  double min_eig_pose = 1e9, min_eig_twist = 1e9, max_asym = 0.0;
  for (unsigned seed = 1; seed <= 25; ++seed) {
    const arma::mat P = make_spd(seed);
    std::mt19937 gen(seed + 100);
    std::normal_distribution<double> nd(0.0, 1.0);
    arma::vec::fixed<4> q({nd(gen), nd(gen), nd(gen), nd(gen)});
    q /= arma::norm(q);
    NavigationState s = make_state(
      q, arma::vec::fixed<3>({nd(gen), nd(gen), nd(gen)}),
      arma::vec::fixed<3>({nd(gen), nd(gen), nd(gen)}),
      arma::vec::fixed<3>({nd(gen), nd(gen), nd(gen)}));
    nav_msgs::msg::Odometry o;
    ASSERT_TRUE(nam::navigation_state_to_odometry(s, P, 42, NamOutputFrames{}, o));
    arma::mat Cp(6, 6), Ct(6, 6);
    for (int r = 0; r < 6; ++r) {
      for (int c = 0; c < 6; ++c) {
        Cp(r, c) = o.pose.covariance[6 * r + c];
        Ct(r, c) = o.twist.covariance[6 * r + c];
      }
    }
    max_asym = std::max(
      max_asym, std::max(arma::abs(Cp - Cp.t()).max(), arma::abs(Ct - Ct.t()).max()));
    arma::vec ep, et;
    ASSERT_TRUE(arma::eig_sym(ep, Cp));
    ASSERT_TRUE(arma::eig_sym(et, Ct));
    min_eig_pose = std::min(min_eig_pose, ep.min());
    min_eig_twist = std::min(min_eig_twist, et.min());
  }
  EXPECT_EQ(max_asym, 0.0);
  EXPECT_GT(min_eig_pose, -1e-12);
  EXPECT_GT(min_eig_twist, -1e-12);
  std::cout << "NAM_A2A6C_OUTPUT_COV_MIN_EIG_POSE=" << min_eig_pose
            << " TWIST=" << min_eig_twist << " MAX_ASYM=" << max_asym << std::endl;
}

TEST(NamRosOutput, QuaternionOutputNormalizedAndXyzwOrder)
{
  const auto q = unit_quat(0.4, 0.2, -0.7);
  NavigationState s = make_state(
    q * 2.5, arma::vec::fixed<3>({0, 0, 0}), arma::vec::fixed<3>({0, 0, 0}),
    arma::vec::fixed<3>({0, 0, 0}));
  nav_msgs::msg::Odometry o;
  ASSERT_TRUE(nam::navigation_state_to_odometry(s, arma::eye(13, 13), 5, NamOutputFrames{}, o));
  const auto & r = o.pose.pose.orientation;
  EXPECT_NEAR(r.x * r.x + r.y * r.y + r.z * r.z + r.w * r.w, 1.0, 1e-14);
  EXPECT_NEAR(r.w, q(0), 1e-14);
  EXPECT_NEAR(r.x, q(1), 1e-14);
  EXPECT_NEAR(r.y, q(2), 1e-14);
  EXPECT_NEAR(r.z, q(3), 1e-14);
}

TEST(NamRosOutput, InvalidInputsRejected)
{
  nav_msgs::msg::Odometry o;
  o.header.frame_id = "unchanged";
  NavigationState s;
  const arma::mat P = arma::eye(13, 13);
  const NamOutputFrames f{};

  // Wrong covariance size / non-finite covariance.
  EXPECT_FALSE(nam::navigation_state_to_odometry(s, arma::eye(12, 12), 0, f, o));
  arma::mat Pn = P;
  Pn(3, 3) = std::nan("");
  EXPECT_FALSE(nam::navigation_state_to_odometry(s, Pn, 0, f, o));
  // Zero quaternion.
  NavigationState sz = s;
  sz.set_quaternion(arma::vec::fixed<4>({0, 0, 0, 0}));
  EXPECT_FALSE(nam::navigation_state_to_odometry(sz, P, 0, f, o));
  // Non-finite state.
  NavigationState sn = s;
  sn.x(8) = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(nam::navigation_state_to_odometry(sn, P, 0, f, o));
  // Unrepresentable stamp.
  EXPECT_FALSE(nam::navigation_state_to_odometry(s, P, nam::kTimestampMax, f, o));
  // Wrong state size.
  NavigationState sw(arma::vec(14, arma::fill::zeros));
  EXPECT_FALSE(nam::navigation_state_to_odometry(sw, P, 0, f, o));
  EXPECT_EQ(o.header.frame_id, "unchanged");
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
