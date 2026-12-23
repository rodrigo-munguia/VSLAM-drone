/**
 * NAM-A2a.1: quaternion normalization covariance transformation.
 */

#include <cmath>
#include <iostream>
#include <limits>

#include <gtest/gtest.h>

#include "covariance_math.hpp"
#include "nam_types.hpp"
#include "quaternion_math.hpp"

using nam::kNavStateDim;
using nam::normalize_quaternion_state_covariance;
using nam::quat_normalize;
using nam::quat_normalize_jacobian;

namespace
{

arma::mat make_spd_with_quat_cross(int n, unsigned seed)
{
  // Factor construction keeps P SPD while guaranteeing nonzero quaternion
  // cross-correlations with the remaining states.
  arma::arma_rng::set_seed(seed);
  arma::mat A = arma::randn(n, n);
  // Amplify quaternion-row coupling into later columns.
  if (n > 4) {
    A(arma::span(0, 3), arma::span(4, n - 1)) *= 2.0;
  }
  arma::mat P = A * A.t();
  return 0.5 * (P + P.t());
}

double max_abs_diff(const arma::mat & A, const arma::mat & B)
{
  return arma::abs(A - B).max();
}

double min_eig(const arma::mat & P)
{
  arma::vec eigval;
  arma::eig_sym(eigval, 0.5 * (P + P.t()));
  return eigval.min();
}

bool is_psd(const arma::mat & P, double tol)
{
  return min_eig(P) >= -tol;
}

bool dense_normalize_transform(
  const arma::vec & x, const arma::mat & P, arma::mat & P_out)
{
  arma::vec::fixed<4> q;
  q = x.subvec(0, 3);
  arma::mat::fixed<4, 4> Jq;
  if (!quat_normalize_jacobian(q, Jq)) {
    return false;
  }

  arma::mat J_full = arma::eye(x.n_elem, x.n_elem);
  J_full(arma::span(0, 3), arma::span(0, 3)) = Jq;
  P_out = J_full * P * J_full.t();
  return true;
}

}  // namespace

TEST(NamCovNormalize, Nav13MatchesDenseReference)
{
  arma::vec x(kNavStateDim, arma::fill::zeros);
  x(0) = 2.0;
  x(1) = -0.5;
  x(2) = 1.0;
  x(3) = 0.25;
  x(7) = 10.0;
  x(11) = -3.0;

  arma::mat P = make_spd_with_quat_cross(kNavStateDim, 11);
  ASSERT_GT(arma::abs(P(arma::span(0, 3), arma::span(4, 12))).max(), 1e-6);
  ASSERT_TRUE(is_psd(P, 1e-12));

  arma::mat P_ref;
  ASSERT_TRUE(dense_normalize_transform(x, P, P_ref));
  const arma::mat P_rr_before = P(arma::span(4, 12), arma::span(4, 12));

  arma::vec x_work = x;
  arma::mat P_work = P;
  ASSERT_TRUE(normalize_quaternion_state_covariance(x_work, P_work));

  EXPECT_NEAR(arma::norm(x_work.subvec(0, 3)), 1.0, 1e-12);
  EXPECT_TRUE(arma::approx_equal(
    x_work.subvec(4, 12), x.subvec(4, 12), "absdiff", 1e-15));

  const double max_abs = max_abs_diff(P_work, P_ref);
  EXPECT_LT(max_abs, 1e-10);
  EXPECT_LT(
    max_abs_diff(P_work(arma::span(4, 12), arma::span(4, 12)), P_rr_before),
    1e-14);

  EXPECT_LT(max_abs_diff(P_work, P_work.t()), 1e-12);
  // Rank deficiency along û is expected (min eigenvalue ≈ 0); allow tiny
  // roundoff negativity only.
  EXPECT_TRUE(is_psd(P_work, 1e-8));
  EXPECT_NEAR(min_eig(P_work), 0.0, 1e-8);

  // Radial uncertainty removed to first order: ûᵀ P_qq û ≈ 0
  const arma::vec u = x_work.subvec(0, 3);
  const double radial = arma::as_scalar(
    u.t() * P_work(arma::span(0, 3), arma::span(0, 3)) * u);
  EXPECT_NEAR(radial, 0.0, 1e-9);

  std::cout << "NAM_A2A1_COV13_MAX_ABS_ERR=" << max_abs << std::endl;
}

TEST(NamCovNormalize, AugmentedPreservesLandmarkBlocks)
{
  constexpr int n_extra = 6;  // two synthetic Cartesian landmarks
  constexpr int n = kNavStateDim + n_extra;

  arma::vec x(n, arma::fill::zeros);
  x(0) = 0.4;
  x(1) = -0.8;
  x(2) = 0.2;
  x(3) = 1.1;
  for (int i = 4; i < n; ++i) {
    x(i) = 0.01 * i;
  }

  arma::mat P = make_spd_with_quat_cross(n, 42);
  ASSERT_GT(
    arma::abs(P(arma::span(0, 3), arma::span(kNavStateDim, n - 1))).max(),
    1e-6);
  ASSERT_TRUE(is_psd(P, 1e-12));

  arma::mat P_ref;
  ASSERT_TRUE(dense_normalize_transform(x, P, P_ref));
  const arma::mat P_mm_before =
    P(arma::span(kNavStateDim, n - 1), arma::span(kNavStateDim, n - 1));

  arma::vec x_work = x;
  arma::mat P_work = P;
  ASSERT_TRUE(normalize_quaternion_state_covariance(x_work, P_work));

  EXPECT_LT(max_abs_diff(P_work, P_ref), 1e-10);
  EXPECT_LT(
    max_abs_diff(
      P_work(arma::span(kNavStateDim, n - 1), arma::span(kNavStateDim, n - 1)),
      P_mm_before),
    1e-14);
  EXPECT_TRUE(is_psd(P_work, 1e-8));

  // Cross block transformed: P_qm' = Jq P_qm
  arma::mat::fixed<4, 4> Jq;
  ASSERT_TRUE(quat_normalize_jacobian(x.subvec(0, 3), Jq));
  const arma::mat P_qm_new_expected =
    Jq * P(arma::span(0, 3), arma::span(kNavStateDim, n - 1));
  EXPECT_LT(
    max_abs_diff(
      P_work(arma::span(0, 3), arma::span(kNavStateDim, n - 1)),
      P_qm_new_expected),
    1e-12);
}

TEST(NamCovNormalize, InvalidInputsDoNotMutate)
{
  arma::vec x(kNavStateDim, arma::fill::zeros);
  x(0) = 1.0;
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim);
  const arma::vec x0 = x;
  const arma::mat P0 = P;

  arma::vec x_bad = x;
  x_bad(0) = 0.0;
  x_bad(1) = 0.0;
  x_bad(2) = 0.0;
  x_bad(3) = 0.0;
  arma::mat P_bad = P;
  EXPECT_FALSE(normalize_quaternion_state_covariance(x_bad, P_bad));
  EXPECT_TRUE(arma::approx_equal(x_bad, arma::vec(kNavStateDim, arma::fill::zeros),
                                 "absdiff", 0.0));
  EXPECT_TRUE(arma::approx_equal(P_bad, P0, "absdiff", 0.0));

  arma::vec x_nan = x0;
  x_nan(5) = std::numeric_limits<double>::quiet_NaN();
  arma::mat P_nan = P0;
  EXPECT_FALSE(normalize_quaternion_state_covariance(x_nan, P_nan));
  EXPECT_TRUE(std::isnan(x_nan(5)));
  EXPECT_TRUE(arma::approx_equal(P_nan, P0, "absdiff", 0.0));

  arma::vec x_dim = x0;
  arma::mat P_mismatch = arma::eye(4, 4);
  EXPECT_FALSE(normalize_quaternion_state_covariance(x_dim, P_mismatch));
  EXPECT_TRUE(arma::approx_equal(x_dim, x0, "absdiff", 0.0));
}
