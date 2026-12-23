/**
 * NAM-A2a.1: quaternion algebra, rotation conventions, Exp map, J_norm FD.
 */

#include <cmath>
#include <iostream>
#include <limits>
#include <random>

#include <gtest/gtest.h>

#include "quaternion_math.hpp"

using nam::kExpMapSmallAngle;
using nam::kQuatNormEps;
using nam::quat_align_sign;
using nam::quat_conjugate;
using nam::quat_exp_map;
using nam::quat_identity;
using nam::quat_log_map;
using nam::quat_multiply;
using nam::quat_normalize;
using nam::quat_normalize_jacobian;
using nam::rotation_matrix_WB;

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

arma::mat::fixed<3, 3> axis_angle_R(int axis, double angle_rad)
{
  arma::mat::fixed<3, 3> R;
  R.eye();
  const double c = std::cos(angle_rad);
  const double s = std::sin(angle_rad);
  if (axis == 0) {
    R(1, 1) = c;
    R(1, 2) = -s;
    R(2, 1) = s;
    R(2, 2) = c;
  } else if (axis == 1) {
    R(0, 0) = c;
    R(0, 2) = s;
    R(2, 0) = -s;
    R(2, 2) = c;
  } else {
    R(0, 0) = c;
    R(0, 1) = -s;
    R(1, 0) = s;
    R(1, 1) = c;
  }
  return R;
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

}  // namespace

TEST(NamQuatAlgebra, IdentityMultiplication)
{
  const auto I = quat_identity();
  const auto q = make_q(0.5, 0.5, 0.5, 0.5);
  EXPECT_TRUE(arma::approx_equal(quat_multiply(I, q), q, "absdiff", kAbsTol));
  EXPECT_TRUE(arma::approx_equal(quat_multiply(q, I), q, "absdiff", kAbsTol));
}

TEST(NamQuatAlgebra, KnownHamiltonProduct)
{
  // i ⊗ j = k  with i=(0,1,0,0), j=(0,0,1,0), k=(0,0,0,1)
  const auto i = make_q(0, 1, 0, 0);
  const auto j = make_q(0, 0, 1, 0);
  const auto k = make_q(0, 0, 0, 1);
  EXPECT_TRUE(arma::approx_equal(quat_multiply(i, j), k, "absdiff", kAbsTol));
  EXPECT_TRUE(arma::approx_equal(quat_multiply(j, i), -k, "absdiff", kAbsTol));
}

TEST(NamQuatAlgebra, Noncommutativity)
{
  arma::vec::fixed<4> qx, qy;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.3, 0, 0}), qx));
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0, 0.4, 0}), qy));
  const auto a = quat_multiply(qx, qy);
  const auto b = quat_multiply(qy, qx);
  EXPECT_GT(arma::norm(a - b), 1e-6);
}

TEST(NamQuatAlgebra, ConjugateAndUnitInverse)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.2, -0.1, 0.3}), q));
  const auto qc = quat_conjugate(q);
  const auto prod = quat_multiply(q, qc);
  EXPECT_NEAR(prod(0), 1.0, kAbsTol);
  EXPECT_NEAR(prod(1), 0.0, kAbsTol);
  EXPECT_NEAR(prod(2), 0.0, kAbsTol);
  EXPECT_NEAR(prod(3), 0.0, kAbsTol);
}

TEST(NamQuatAlgebra, CompositionMatchesRotationMatrices)
{
  arma::vec::fixed<4> q1, q2;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.5, 0.1, -0.2}), q1));
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({-0.2, 0.4, 0.3}), q2));
  arma::mat::fixed<3, 3> R1, R2, R12;
  ASSERT_TRUE(rotation_matrix_WB(q1, R1));
  ASSERT_TRUE(rotation_matrix_WB(q2, R2));
  ASSERT_TRUE(rotation_matrix_WB(quat_multiply(q1, q2), R12));
  EXPECT_LT(max_abs_diff(R12, R1 * R2), kRotTol);
}

TEST(NamQuatAlgebra, OppositeSignsSameRotation)
{
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.7, -0.2, 0.1}), q));
  arma::mat::fixed<3, 3> Rp, Rm;
  ASSERT_TRUE(rotation_matrix_WB(q, Rp));
  ASSERT_TRUE(rotation_matrix_WB(-q, Rm));
  EXPECT_LT(max_abs_diff(Rp, Rm), kRotTol);
}

TEST(NamRotationConvention, PositiveNinetyAboutAxes)
{
  const double a = arma::datum::pi / 2.0;
  for (int axis = 0; axis < 3; ++axis) {
    arma::vec::fixed<3> phi;
    phi.zeros();
    phi(axis) = a;
    arma::vec::fixed<4> q;
    ASSERT_TRUE(quat_exp_map(phi, q));
    arma::mat::fixed<3, 3> R;
    ASSERT_TRUE(rotation_matrix_WB(q, R));
    const arma::mat::fixed<3, 3> R_ref = axis_angle_R(axis, a);
    EXPECT_LT(max_abs_diff(R, R_ref), kRotTol) << "axis " << axis;

    EXPECT_NEAR(arma::det(R), 1.0, kRotTol);
    EXPECT_LT(max_abs_diff(R.t() * R, arma::eye<arma::mat>(3, 3)), kRotTol);

    // Body +e_axis maps under positive rotation (sanity on direction).
    arma::vec::fixed<3> e;
    e.zeros();
    e(axis) = 1.0;
    const arma::vec w = R * e;
    EXPECT_NEAR(arma::norm(w - e), 0.0, kRotTol);
  }
}

TEST(NamRotationConvention, NoncommutingComposition)
{
  const double a = arma::datum::pi / 2.0;
  arma::vec::fixed<4> qx, qy;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({a, 0, 0}), qx));
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0, a, 0}), qy));
  arma::mat::fixed<3, 3> Rxy, Ryx, Rx, Ry;
  ASSERT_TRUE(rotation_matrix_WB(quat_multiply(qx, qy), Rxy));
  ASSERT_TRUE(rotation_matrix_WB(quat_multiply(qy, qx), Ryx));
  ASSERT_TRUE(rotation_matrix_WB(qx, Rx));
  ASSERT_TRUE(rotation_matrix_WB(qy, Ry));
  EXPECT_LT(max_abs_diff(Rxy, Rx * Ry), kRotTol);
  EXPECT_GT(max_abs_diff(Rxy, Ryx), 0.1);
}

TEST(NamRotationConvention, BodyToWorldDirection)
{
  // +90° about world Z: body +X → world +Y.
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0, 0, arma::datum::pi / 2.0}), q));
  arma::mat::fixed<3, 3> R;
  ASSERT_TRUE(rotation_matrix_WB(q, R));
  const arma::vec v_w = R * arma::vec({1.0, 0.0, 0.0});
  EXPECT_NEAR(v_w(0), 0.0, kRotTol);
  EXPECT_NEAR(v_w(1), 1.0, kRotTol);
  EXPECT_NEAR(v_w(2), 0.0, kRotTol);
  const arma::vec v_b = R.t() * v_w;
  EXPECT_NEAR(v_b(0), 1.0, kRotTol);
}

TEST(NamExpMap, ZeroAndSmall)
{
  arma::vec::fixed<4> q0, q_tiny, q_edge;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0, 0, 0}), q0));
  EXPECT_TRUE(arma::approx_equal(q0, quat_identity(), "absdiff", kAbsTol));

  const double t = 0.1 * kExpMapSmallAngle;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({t, 0, 0}), q_tiny));
  EXPECT_NEAR(arma::norm(q_tiny), 1.0, kAbsTol);
  EXPECT_NEAR(q_tiny(1), 0.5 * t, 1e-14);

  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({kExpMapSmallAngle, 0, 0}), q_edge));
  arma::vec::fixed<4> q_above;
  ASSERT_TRUE(quat_exp_map(
    arma::vec::fixed<3>({kExpMapSmallAngle * 10.0, 0, 0}), q_above));
  EXPECT_NEAR(arma::norm(q_edge), 1.0, kAbsTol);
  EXPECT_NEAR(arma::norm(q_above), 1.0, kAbsTol);
}

TEST(NamExpMap, KnownSingleAxisAndComposition)
{
  const double a = 0.75;
  arma::vec::fixed<4> q;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0, a, 0}), q));
  EXPECT_NEAR(q(0), std::cos(0.5 * a), kAbsTol);
  EXPECT_NEAR(q(2), std::sin(0.5 * a), kAbsTol);

  arma::vec::fixed<4> q1, q2, q12;
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.2, 0, 0}), q1));
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.3, 0, 0}), q2));
  ASSERT_TRUE(quat_exp_map(arma::vec::fixed<3>({0.5, 0, 0}), q12));
  const auto prod = quat_multiply(q1, q2);
  // Align signs before comparing unit quaternions.
  EXPECT_TRUE(arma::approx_equal(
    quat_align_sign(prod, q12), q12, "absdiff", 1e-12));
}

TEST(NamNormalize, NonUnitAndInvalid)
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

  arma::mat::fixed<3, 3> R_pos, R_neg;
  ASSERT_TRUE(rotation_matrix_WB(make_q(2, 0, 0, 0), R_pos));
  ASSERT_TRUE(rotation_matrix_WB(make_q(-2, 0, 0, 0), R_neg));
  EXPECT_LT(max_abs_diff(R_pos, R_neg), kRotTol);
}

TEST(NamNormalizeJacobian, FiniteDifferences)
{
  struct Case {
    const char * name;
    arma::vec::fixed<4> q;
  };
  const Case cases[] = {
    {"identity", make_q(1, 0, 0, 0)},
    {"unit_tilted", make_q(0.5, 0.5, 0.5, 0.5)},
    {"nonunit", make_q(3.0, -1.0, 2.0, 0.5)},
  };

  double global_max_abs = 0.0;
  for (const Case & c : cases) {
    arma::mat::fixed<4, 4> J_an, J_fd, J_fd2;
    ASSERT_TRUE(quat_normalize_jacobian(c.q, J_an)) << c.name;
    ASSERT_TRUE(fd_normalize_jacobian(c.q, kFdEps, J_fd)) << c.name;
    const double max_abs = max_abs_diff(J_an, J_fd);
    global_max_abs = std::max(global_max_abs, max_abs);
    const double scale = std::max(1.0, arma::abs(J_fd).max());
    EXPECT_LT(max_abs, kFdAbsTol) << c.name;
    EXPECT_LT(max_abs / scale, kFdRelTol) << c.name;

    // Radial null: J * q ≈ 0
    const arma::vec Jq = J_an * c.q;
    EXPECT_LT(arma::norm(Jq), 1e-10) << c.name;

    // Second epsilon for stability
    ASSERT_TRUE(fd_normalize_jacobian(c.q, 1e-7, J_fd2)) << c.name;
    EXPECT_LT(max_abs_diff(J_an, J_fd2), 5e-8) << c.name;
  }

  std::mt19937 rng(20261217);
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
    const double max_abs = max_abs_diff(J_an, J_fd);
    global_max_abs = std::max(global_max_abs, max_abs);
    EXPECT_LT(max_abs, kFdAbsTol) << "random " << i;
  }

  // Publish for the report via stdout when tests run under colcon.
  std::cout << "NAM_A2A1_J_NORM_MAX_ABS_ERR=" << global_max_abs << std::endl;

  // Unit quaternion projector: J = I − q qᵀ
  arma::vec::fixed<4> q_unit;
  ASSERT_TRUE(quat_normalize(make_q(0.2, -0.4, 0.5, 0.1), q_unit));
  arma::mat::fixed<4, 4> J_u;
  ASSERT_TRUE(quat_normalize_jacobian(q_unit, J_u));
  arma::mat::fixed<4, 4> I4;
  I4.eye();
  EXPECT_LT(max_abs_diff(J_u, I4 - q_unit * q_unit.t()), 1e-12);
}

TEST(NamNormalizeJacobian, RejectsInvalidWithoutMutation)
{
  arma::mat::fixed<4, 4> J;
  J.fill(3.0);
  EXPECT_FALSE(quat_normalize_jacobian(make_q(0, 0, 0, 0), J));
  EXPECT_NEAR(J(0, 0), 3.0, 0.0);
  (void)kQuatNormEps;
}

TEST(NamQuatLogMap, KnownAnswersAndRoundTrip)
{
  arma::vec::fixed<3> phi;
  ASSERT_TRUE(quat_log_map(quat_identity(), phi));
  EXPECT_LT(arma::norm(phi), 1e-15);

  arma::vec::fixed<4> q_neg_I = -quat_identity();
  ASSERT_TRUE(quat_log_map(q_neg_I, phi));
  EXPECT_LT(arma::norm(phi), 1e-15);

  double max_log_err = 0.0;
  double max_exp_log = 0.0;
  double max_log_exp = 0.0;
  for (int axis = 0; axis < 3; ++axis) {
    for (double ang : {0.01, 0.5, 1.0, M_PI / 2.0, 2.0}) {
      arma::vec::fixed<3> phi_true;
      phi_true.zeros();
      phi_true(axis) = ang;
      arma::vec::fixed<4> q;
      // Independent: half-angle formula
      const double half = 0.5 * ang;
      q(0) = std::cos(half);
      q(1) = q(2) = q(3) = 0.0;
      q(axis + 1) = std::sin(half);
      ASSERT_TRUE(quat_log_map(q, phi));
      const double e = arma::norm(phi - phi_true);
      max_log_err = std::max(max_log_err, e);
      EXPECT_LT(e, 1e-12) << "axis=" << axis << " ang=" << ang;

      arma::vec::fixed<4> q_rt;
      ASSERT_TRUE(quat_exp_map(phi, q_rt));
      arma::vec::fixed<4> qa = quat_align_sign(q_rt, q);
      max_exp_log = std::max(max_exp_log, arma::norm(qa - q));
    }
  }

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

  // Nonunit input
  arma::vec::fixed<4> q_scaled = make_q(2.0, 0.0, 0.0, 0.0);
  ASSERT_TRUE(quat_log_map(q_scaled, phi));
  EXPECT_LT(arma::norm(phi), 1e-14);

  // Near 180°: magnitude ≈ π
  arma::vec::fixed<3> phi180;
  phi180.zeros();
  phi180(2) = M_PI - 1e-6;
  arma::vec::fixed<4> q180;
  ASSERT_TRUE(quat_exp_map(phi180, q180));
  ASSERT_TRUE(quat_log_map(q180, phi));
  EXPECT_NEAR(arma::norm(phi), M_PI - 1e-6, 1e-8);

  std::cout << "NAM_A2A6B2B1A_LOG_KNOWN_MAX=" << max_log_err
            << " EXP_LOG=" << max_exp_log
            << " LOG_EXP=" << max_log_exp << std::endl;
  EXPECT_LT(max_log_err, 1e-12);
  EXPECT_LT(max_log_exp, 1e-10);
}
