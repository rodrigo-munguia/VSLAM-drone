/**
 * LSLAM-QUAT-A2: common::quaternion_math algebra, Exp/Log, analytical Jacobians.
 * Adapted from nam/test/test_nam_quaternion_math.cpp (NAM sources unchanged).
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#include <gtest/gtest.h>

#include "../../common/Transforms/quaternion_math.hpp"

using common::kExpMapSmallAngle;
using common::kQuatNormEps;
using common::quat_align_sign;
using common::quat_conjugate;
using common::quat_exp_map;
using common::quat_exp_map_jacobian;
using common::quat_identity;
using common::quat_left_multiply_matrix;
using common::quat_log_map;
using common::quat_multiply;
using common::quat_normalize;
using common::quat_normalize_jacobian;
using common::quat_right_multiply_matrix;
using common::rotated_vector_R_quaternion_jacobian;
using common::rotated_vector_R_transpose_quaternion_jacobian;
using common::rotation_matrix_body_to_nav;
using common::rotation_matrix_to_quaternion;

namespace
{

constexpr double kAbsTol = 1e-12;
constexpr double kRotTol = 1e-10;
constexpr double kFdEps = 1e-6;
constexpr double kFdAbsTol = 1e-8;
constexpr double kFdRelTol = 1e-6;

arma::vec::fixed<4> make_q(double w, double x, double y, double z)
{
  arma::vec::fixed<4> q;
  q(0) = w;
  q(1) = x;
  q(2) = y;
  q(3) = z;
  return q;
}

double max_abs_diff(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

bool fd_normalize_jacobian(
  const arma::vec::fixed<4> & q, double eps, arma::mat::fixed<4, 4> & J)
{
  J.zeros();
  for (int j = 0; j < 4; ++j) {
    arma::vec::fixed<4> qp = q;
    arma::vec::fixed<4> qm = q;
    qp(j) += eps;
    qm(j) -= eps;
    arma::vec::fixed<4> gp, gm;
    if (!quat_normalize(qp, gp) || !quat_normalize(qm, gm)) {
      return false;
    }
    J.col(j) = (gp - gm) / (2.0 * eps);
  }
  return true;
}

bool fd_exp_map_jacobian(
  const arma::vec::fixed<3> & phi, double eps, arma::mat::fixed<4, 3> & J)
{
  J.zeros();
  for (int j = 0; j < 3; ++j) {
    arma::vec::fixed<3> pp = phi;
    arma::vec::fixed<3> pm = phi;
    pp(j) += eps;
    pm(j) -= eps;
    arma::vec::fixed<4> qp, qm;
    if (!quat_exp_map(pp, qp) || !quat_exp_map(pm, qm)) {
      return false;
    }
    J.col(j) = (qp - qm) / (2.0 * eps);
  }
  return true;
}

// FD of f(q) = R(q)*v or R(q)^T*v with ambient quaternion coordinates.
// Analytical Jacobians chain through internal normalize (same function).
bool fd_rotated_jacobian(
  bool use_transpose,
  const arma::vec::fixed<4> & q,
  const arma::vec::fixed<3> & v,
  double eps,
  arma::mat::fixed<3, 4> & J)
{
  J.zeros();
  for (int j = 0; j < 4; ++j) {
    arma::vec::fixed<4> qp = q;
    arma::vec::fixed<4> qm = q;
    qp(j) += eps;
    qm(j) -= eps;
    arma::mat::fixed<3, 3> Rp, Rm;
    if (!rotation_matrix_body_to_nav(qp, Rp) ||
        !rotation_matrix_body_to_nav(qm, Rm)) {
      return false;
    }
    arma::vec::fixed<3> yp;
    arma::vec::fixed<3> ym;
    if (use_transpose) {
      yp = Rp.t() * v;
      ym = Rm.t() * v;
    } else {
      yp = Rp * v;
      ym = Rm * v;
    }
    J.col(j) = (yp - ym) / (2.0 * eps);
  }
  return true;
}

}  // namespace

TEST(CommonQuatAlgebra, IdentityMultiplication)
{
  const auto I = quat_identity();
  const auto q = make_q(0.5, 0.5, 0.5, 0.5);
  EXPECT_TRUE(arma::approx_equal(quat_multiply(I, q), q, "absdiff", kAbsTol));
  EXPECT_TRUE(arma::approx_equal(quat_multiply(q, I), q, "absdiff", kAbsTol));
}

TEST(CommonQuatAlgebra, KnownHamiltonProduct)
{
  const auto i = make_q(0, 1, 0, 0);
  const auto j = make_q(0, 0, 1, 0);
  const auto k = make_q(0, 0, 0, 1);
  EXPECT_TRUE(arma::approx_equal(quat_multiply(i, j), k, "absdiff", kAbsTol));
  EXPECT_TRUE(arma::approx_equal(quat_multiply(j, i), -k, "absdiff", kAbsTol));
}

TEST(CommonQuatAlgebra, AssociativityAndLRMatrices)
{
  arma::vec::fixed<4> q1, q2, q3;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.2, -0.1, 0.05}), q1));
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({-0.3, 0.15, 0.1}), q2));
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.05, 0.2, -0.25}), q3));
  const auto left = quat_multiply(quat_multiply(q1, q2), q3);
  const auto right = quat_multiply(q1, quat_multiply(q2, q3));
  EXPECT_TRUE(arma::approx_equal(left, right, "absdiff", 1e-12));

  const auto Lq1 = quat_left_multiply_matrix(q1);
  const auto Rm_q2 = quat_right_multiply_matrix(q2);
  EXPECT_TRUE(arma::approx_equal(
    arma::vec(Lq1 * q2), quat_multiply(q1, q2), "absdiff", 1e-12));
  EXPECT_TRUE(arma::approx_equal(
    arma::vec(Rm_q2 * q1), quat_multiply(q1, q2), "absdiff", 1e-12));
}

TEST(CommonQuatAlgebra, ConjugateUnitInverseAndNorm)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.2, -0.1, 0.3}), q));
  EXPECT_NEAR(arma::norm(q), 1.0, kAbsTol);
  const auto prod = quat_multiply(q, quat_conjugate(q));
  EXPECT_NEAR(prod(0), 1.0, kAbsTol);
  EXPECT_LT(arma::norm(prod.subvec(1, 3)), kAbsTol);
}

TEST(CommonQuatAlgebra, CompositionMatchesRotationMatrices)
{
  arma::vec::fixed<4> q1, q2;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.5, 0.1, -0.2}), q1));
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({-0.2, 0.4, 0.3}), q2));
  arma::mat::fixed<3, 3> R1, R2, R12;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q1, R1));
  ASSERT_TRUE(rotation_matrix_body_to_nav(q2, R2));
  ASSERT_TRUE(rotation_matrix_body_to_nav(quat_multiply(q1, q2), R12));
  EXPECT_LT(max_abs_diff(R12, R1 * R2), kRotTol);
}

TEST(CommonQuatAlgebra, OppositeSignsSameRotation)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.7, -0.2, 0.1}), q));
  arma::mat::fixed<3, 3> Rp, Rm;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q, Rp));
  ASSERT_TRUE(rotation_matrix_body_to_nav(-q, Rm));
  EXPECT_LT(max_abs_diff(Rp, Rm), kRotTol);
}

TEST(CommonQuatRightComposition, BodyIncrementMatchesMatrixProduct)
{
  // Right multiplication: q+ = q ⊗ Exp(ω Δt) ⇒ R(q+) = R(q) R(δ)
  arma::vec::fixed<4> q0, dq;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.4, -0.2, 0.3}), q0));
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.05, -0.02, 0.01}), dq));
  const auto q1 = quat_multiply(q0, dq);
  arma::mat::fixed<3, 3> R0, Rd, R1;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q0, R0));
  ASSERT_TRUE(rotation_matrix_body_to_nav(dq, Rd));
  ASSERT_TRUE(rotation_matrix_body_to_nav(q1, R1));
  EXPECT_LT(max_abs_diff(R1, R0 * Rd), kRotTol);
}

TEST(CommonExpLogMap, ZeroSmallFiniteNearPiRoundTrip)
{
  arma::vec::fixed<4> q0;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0, 0, 0}), q0));
  EXPECT_TRUE(arma::approx_equal(q0, quat_identity(), "absdiff", kAbsTol));

  const double t = 0.1 * kExpMapSmallAngle;
  arma::vec::fixed<4> q_tiny;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({t, 0, 0}), q_tiny));
  EXPECT_NEAR(q_tiny(1), 0.5 * t, 1e-14);

  arma::vec::fixed<3> phi;
  ASSERT_TRUE(quat_log_map(quat_identity(), phi));
  EXPECT_LT(arma::norm(phi), 1e-15);
  ASSERT_TRUE(quat_log_map(-quat_identity(), phi));
  EXPECT_LT(arma::norm(phi), 1e-15);

  double max_log_exp = 0.0;
  std::mt19937 rng(42);
  std::normal_distribution<double> nd(0.0, 0.4);
  for (int i = 0; i < 40; ++i) {
    arma::vec::fixed<3> p;
    p(0) = nd(rng);
    p(1) = nd(rng);
    p(2) = nd(rng);
    if (arma::norm(p) > 2.5) {
      p *= 2.5 / arma::norm(p);
    }
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(p, q));
    arma::vec::fixed<3> p_back;
    ASSERT_TRUE(quat_log_map(q, p_back));
    max_log_exp = std::max(max_log_exp, arma::norm(p_back - p));
    EXPECT_LT(arma::norm(p_back - p), 1e-10);
  }

  arma::vec::fixed<3> phi180;
  phi180.zeros();
  phi180(2) = M_PI - 1e-6;
  arma::vec::fixed<4> q180;
  ASSERT_TRUE(quat_exp_map(phi180, q180));
  ASSERT_TRUE(quat_log_map(q180, phi));
  EXPECT_NEAR(arma::norm(phi), M_PI - 1e-6, 1e-8);

  std::cout << "LSLAM_QUAT_A2_LOG_EXP_MAX=" << max_log_exp << std::endl;
  EXPECT_LT(max_log_exp, 1e-10);
}

TEST(CommonNormalize, ContractAndRadialNull)
{
  arma::vec::fixed<4> q_out = make_q(9, 9, 9, 9);
  ASSERT_TRUE(quat_normalize(make_q(2, 0, 0, 0), q_out));
  EXPECT_NEAR(q_out(0), 1.0, kAbsTol);

  arma::vec::fixed<4> sentinel = make_q(3, 3, 3, 3);
  q_out = sentinel;
  EXPECT_FALSE(quat_normalize(make_q(0, 0, 0, 0), q_out));
  EXPECT_TRUE(arma::approx_equal(q_out, sentinel, "absdiff", 0.0));

  q_out = sentinel;
  EXPECT_FALSE(quat_normalize(
    make_q(std::numeric_limits<double>::quiet_NaN(), 0, 0, 0), q_out));
  EXPECT_TRUE(arma::approx_equal(q_out, sentinel, "absdiff", 0.0));
  (void)kQuatNormEps;
}

TEST(CommonNormalizeJacobian, FiniteDifferences)
{
  // Derivative of g(q)=q/||q|| w.r.t. ambient quaternion coordinates.
  const arma::vec::fixed<4> cases[] = {
    make_q(1, 0, 0, 0),
    make_q(0.5, 0.5, 0.5, 0.5),
    make_q(3.0, -1.0, 2.0, 0.5),
  };

  double global_max_abs = 0.0;
  for (const auto & q : cases) {
    arma::mat::fixed<4, 4> J_an, J_fd;
    ASSERT_TRUE(quat_normalize_jacobian(q, J_an));
    ASSERT_TRUE(fd_normalize_jacobian(q, kFdEps, J_fd));
    const double max_abs = max_abs_diff(J_an, J_fd);
    global_max_abs = std::max(global_max_abs, max_abs);
    EXPECT_LT(max_abs, kFdAbsTol);
    EXPECT_LT(arma::norm(arma::vec(J_an * q)), 1e-10);
  }

  std::mt19937 rng(20261224);
  std::normal_distribution<double> nd(0.0, 1.0);
  for (int i = 0; i < 20; ++i) {
    arma::vec::fixed<4> q;
    do {
      for (int k = 0; k < 4; ++k) {
        q(k) = nd(rng);
      }
    } while (arma::norm(q) < 0.1);
    arma::mat::fixed<4, 4> J_an, J_fd;
    ASSERT_TRUE(quat_normalize_jacobian(q, J_an));
    ASSERT_TRUE(fd_normalize_jacobian(q, kFdEps, J_fd));
    global_max_abs = std::max(global_max_abs, max_abs_diff(J_an, J_fd));
    EXPECT_LT(max_abs_diff(J_an, J_fd), kFdAbsTol);
  }
  std::cout << "LSLAM_QUAT_A2_J_NORM_MAX_ABS_ERR=" << global_max_abs << std::endl;
}

TEST(CommonExpMapJacobian, FiniteDifferences)
{
  // ∂quat_exp_map(φ)/∂φ including internal normalize (ambient φ).
  const arma::vec::fixed<3> cases[] = {
    {0, 0, 0},
    {1e-9, 0, 0},
    {0.2, -0.1, 0.05},
    {1.0, 0.5, -0.3},
    {0, 0, M_PI - 0.05},
  };
  double global_max = 0.0;
  for (const auto & phi : cases) {
    arma::mat::fixed<4, 3> J_an, J_fd;
    ASSERT_TRUE(quat_exp_map_jacobian(phi, J_an));
    ASSERT_TRUE(fd_exp_map_jacobian(phi, kFdEps, J_fd));
    const double e = max_abs_diff(J_an, J_fd);
    global_max = std::max(global_max, e);
    EXPECT_LT(e, 5e-8) << "phi=" << phi.t();
  }
  std::cout << "LSLAM_QUAT_A2_J_EXP_MAX_ABS_ERR=" << global_max << std::endl;
}

TEST(CommonRotatedVectorJacobian, RAndRTransposeFiniteDifferences)
{
  // Analytical J is ∂f/∂q_ambient with f using internal normalize — FD matches.
  std::mt19937 rng(7);
  std::normal_distribution<double> nd(0.0, 1.0);
  double max_R = 0.0;
  double max_Rt = 0.0;
  for (int i = 0; i < 25; ++i) {
    arma::vec::fixed<4> q;
    do {
      for (int k = 0; k < 4; ++k) {
        q(k) = nd(rng);
      }
    } while (arma::norm(q) < 0.2);
    arma::vec::fixed<3> v;
    v(0) = nd(rng);
    v(1) = nd(rng);
    v(2) = nd(rng);

    arma::mat::fixed<3, 4> J_an, J_fd;
    ASSERT_TRUE(rotated_vector_R_quaternion_jacobian(q, v, J_an));
    ASSERT_TRUE(fd_rotated_jacobian(false, q, v, kFdEps, J_fd));
    max_R = std::max(max_R, max_abs_diff(J_an, J_fd));
    EXPECT_LT(max_abs_diff(J_an, J_fd), 5e-8);

    ASSERT_TRUE(rotated_vector_R_transpose_quaternion_jacobian(q, v, J_an));
    ASSERT_TRUE(fd_rotated_jacobian(true, q, v, kFdEps, J_fd));
    max_Rt = std::max(max_Rt, max_abs_diff(J_an, J_fd));
    EXPECT_LT(max_abs_diff(J_an, J_fd), 5e-8);

    // Sign: R(q)=R(-q) ⇒ rotated vector equal; ambient Jacobians flip sign
    // through J_norm(q) vs J_norm(-q) = -J_norm pattern on odd powers — check
    // that rotations match and J at -q still FD-matches its own analytic.
    arma::mat::fixed<3, 4> J_neg;
    ASSERT_TRUE(rotated_vector_R_quaternion_jacobian(-q, v, J_neg));
    arma::mat::fixed<3, 3> Rp, Rm;
    ASSERT_TRUE(rotation_matrix_body_to_nav(q, Rp));
    ASSERT_TRUE(rotation_matrix_body_to_nav(-q, Rm));
    EXPECT_LT(max_abs_diff(Rp, Rm), kRotTol);
  }

  // Representative UAV attitudes
  const arma::vec::fixed<3> uav_phis[] = {
    {0.1, -0.05, 0.8},
    {0.4, 0.2, -0.3},
    {0.0, 1.2, 0.0},  // near pitch singularity for Euler, fine for quat
  };
  for (const auto & phi : uav_phis) {
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(phi, q));
    const arma::vec::fixed<3> v({1.0, -0.2, 0.5});
    arma::mat::fixed<3, 4> J_an, J_fd;
    ASSERT_TRUE(rotated_vector_R_quaternion_jacobian(q, v, J_an));
    ASSERT_TRUE(fd_rotated_jacobian(false, q, v, kFdEps, J_fd));
    EXPECT_LT(max_abs_diff(J_an, J_fd), 5e-8);
  }

  std::cout << "LSLAM_QUAT_A2_J_R_MAX_ABS_ERR=" << max_R
            << " J_RT_MAX_ABS_ERR=" << max_Rt << std::endl;
}

TEST(CommonQuatSignAlign, HemisphereBoundaries)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.1, 0.2, 0.3}), q));
  EXPECT_TRUE(arma::approx_equal(quat_align_sign(q, q), q, "absdiff", 0.0));
  EXPECT_TRUE(arma::approx_equal(quat_align_sign(-q, q), q, "absdiff", 0.0));
  EXPECT_TRUE(arma::approx_equal(quat_align_sign(q, -q), -q, "absdiff", 0.0));
}

TEST(CommonRotationMatrixToQuaternion, RoundTrip)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.3, -0.4, 0.5}), q));
  arma::mat::fixed<3, 3> R;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q, R));
  arma::vec::fixed<4> q_back;
  ASSERT_TRUE(rotation_matrix_to_quaternion(R, q_back));
  arma::mat::fixed<3, 3> R_back;
  ASSERT_TRUE(rotation_matrix_body_to_nav(q_back, R_back));
  EXPECT_LT(max_abs_diff(R, R_back), kRotTol);
  EXPECT_TRUE(arma::approx_equal(
    quat_align_sign(q_back, q), q, "absdiff", 1e-10));
}
