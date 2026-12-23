/**
 * NAM-A2a.1: navigation-state layout and validity.
 */

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "nam_types.hpp"

using nam::NavigationState;
using nam::kNavStateDim;
using nam::kOmegaDim;
using nam::kOmegaIdx0;
using nam::kPosDim;
using nam::kPosIdx0;
using nam::kQuatDim;
using nam::kQuatIdx0;
using nam::kVelDim;
using nam::kVelIdx0;

TEST(NamNavigationState, DimensionIsThirteen)
{
  EXPECT_EQ(kNavStateDim, 13);
  EXPECT_EQ(kQuatDim + kOmegaDim + kPosDim + kVelDim, kNavStateDim);
}

TEST(NamNavigationState, IndexRangesNonOverlapping)
{
  EXPECT_EQ(kQuatIdx0, 0);
  EXPECT_EQ(kQuatIdx0 + kQuatDim, kOmegaIdx0);
  EXPECT_EQ(kOmegaIdx0 + kOmegaDim, kPosIdx0);
  EXPECT_EQ(kPosIdx0 + kPosDim, kVelIdx0);
  EXPECT_EQ(kVelIdx0 + kVelDim, kNavStateDim);
}

TEST(NamNavigationState, ReferenceZeroIdentityAttitude)
{
  const NavigationState s = NavigationState::ReferenceZero();
  ASSERT_TRUE(s.has_exact_nav_dimension());
  ASSERT_TRUE(s.is_finite());

  EXPECT_NEAR(s.x(0), 1.0, 1e-15);
  EXPECT_NEAR(s.x(1), 0.0, 1e-15);
  EXPECT_NEAR(s.x(2), 0.0, 1e-15);
  EXPECT_NEAR(s.x(3), 0.0, 1e-15);
  for (int i = 4; i < kNavStateDim; ++i) {
    EXPECT_NEAR(s.x(i), 0.0, 1e-15) << "index " << i;
  }
}

TEST(NamNavigationState, AccessorsPreserveOrdering)
{
  NavigationState s = NavigationState::ReferenceZero();
  arma::vec::fixed<4> q;
  q(0) = 0.5;
  q(1) = 0.5;
  q(2) = 0.5;
  q(3) = 0.5;
  arma::vec::fixed<3> w;
  w(0) = 0.1;
  w(1) = 0.2;
  w(2) = 0.3;
  arma::vec::fixed<3> p;
  p(0) = 1.0;
  p(1) = 2.0;
  p(2) = 3.0;
  arma::vec::fixed<3> v;
  v(0) = 4.0;
  v(1) = 5.0;
  v(2) = 6.0;

  s.set_quaternion(q);
  s.set_omega_body(w);
  s.set_position_world(p);
  s.set_velocity_world(v);

  EXPECT_TRUE(arma::approx_equal(s.quaternion(), q, "absdiff", 1e-15));
  EXPECT_TRUE(arma::approx_equal(s.omega_body(), w, "absdiff", 1e-15));
  EXPECT_TRUE(arma::approx_equal(s.position_world(), p, "absdiff", 1e-15));
  EXPECT_TRUE(arma::approx_equal(s.velocity_world(), v, "absdiff", 1e-15));

  EXPECT_NEAR(s.x(0), 0.5, 1e-15);
  EXPECT_NEAR(s.x(4), 0.1, 1e-15);
  EXPECT_NEAR(s.x(7), 1.0, 1e-15);
  EXPECT_NEAR(s.x(10), 4.0, 1e-15);
}

TEST(NamNavigationState, RejectsNonfiniteAndBadQuatNorm)
{
  NavigationState s = NavigationState::ReferenceZero();
  EXPECT_TRUE(s.quaternion_norm_ok());

  s.x(2) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(s.is_finite());
  EXPECT_FALSE(s.quaternion_norm_ok());

  s = NavigationState::ReferenceZero();
  s.x(0) = 0.0;
  s.x(1) = 0.0;
  s.x(2) = 0.0;
  s.x(3) = 0.0;
  EXPECT_FALSE(s.quaternion_norm_ok());

  arma::vec short_vec(4, arma::fill::zeros);
  short_vec(0) = 1.0;
  EXPECT_FALSE(NavigationState::has_nav_dimension(short_vec) &&
               static_cast<int>(short_vec.n_elem) == kNavStateDim);
}
