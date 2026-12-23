// VMT-IMPL-A8a3 orientation directional uncertainty tests.

#include "ros/orientation_uncertainty_viz.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

using vmt::AxisDirectionalUncertainty;
using vmt::directional_axis_uncertainty;
using vmt::skew_symmetric;

TEST(OrientationUncertainty, SkewAntiSymmetric)
{
  const cv::Vec3d a(0.2, -0.5, 0.8);
  const cv::Matx33d S = skew_symmetric(a);
  EXPECT_NEAR(S(0, 0), 0.0, 1e-15);
  EXPECT_NEAR(S(1, 1), 0.0, 1e-15);
  EXPECT_NEAR(S(2, 2), 0.0, 1e-15);
  EXPECT_NEAR(S(0, 1), -S(1, 0), 1e-15);
  EXPECT_NEAR((S * a)[0], 0.0, 1e-12);
  EXPECT_NEAR((S * a)[1], 0.0, 1e-12);
  EXPECT_NEAR((S * a)[2], 0.0, 1e-12);
}

TEST(OrientationUncertainty, IsotropicTangentPlane)
{
  // Isotropic P_tt = σ² I → Σ_a = σ² (I - a aᵀ) for unit a.
  const double sigma2 = 0.04;
  const cv::Matx33d Ptt = cv::Matx33d::eye() * sigma2;
  const cv::Vec3d a(0.0, 0.0, 1.0);
  AxisDirectionalUncertainty out;
  ASSERT_TRUE(directional_axis_uncertainty(a, Ptt, out));
  ASSERT_TRUE(out.ok);
  EXPECT_NEAR(out.lambda1, sigma2, 1e-9);
  EXPECT_NEAR(out.lambda2, sigma2, 1e-9);
  EXPECT_NEAR(std::abs(out.u1.dot(a)), 0.0, 1e-6);
  EXPECT_NEAR(std::abs(out.u2.dot(a)), 0.0, 1e-6);
}

TEST(OrientationUncertainty, AnisotropicPreserved)
{
  // Large uncertainty about map X only.
  cv::Matx33d Ptt = cv::Matx33d::zeros();
  Ptt(0, 0) = 0.25;
  Ptt(1, 1) = 0.01;
  Ptt(2, 2) = 0.01;
  const cv::Vec3d a(0.0, 0.0, 1.0);
  AxisDirectionalUncertainty out;
  ASSERT_TRUE(directional_axis_uncertainty(a, Ptt, out));
  ASSERT_TRUE(out.ok);
  // Tangents in XY: unequal principal values expected.
  EXPECT_GT(out.lambda1 + out.lambda2, 0.05);
  EXPECT_NE(out.lambda1, out.lambda2);
}

TEST(OrientationUncertainty, RejectsInvalid)
{
  AxisDirectionalUncertainty out;
  cv::Matx33d Pbad = cv::Matx33d::eye();
  Pbad(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(directional_axis_uncertainty(cv::Vec3d(1, 0, 0), Pbad, out));
  EXPECT_FALSE(directional_axis_uncertainty(cv::Vec3d(0, 0, 0), cv::Matx33d::eye(), out));
}
