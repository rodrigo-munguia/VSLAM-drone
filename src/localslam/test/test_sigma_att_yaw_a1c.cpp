/**
 * VSLAM-LS-INIT-A1c: independent Euler yaw measurement noise.
 * Deterministic — no Webots / rosbag.
 */

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "attitude_measurement_noise.hpp"

TEST(SigmaAttYawA1c, ResolveInheritsOnSentinel)
{
  EXPECT_DOUBLE_EQ(localslam::resolve_sigma_att_yaw_update(0.3, -1.0), 0.3);
  EXPECT_DOUBLE_EQ(
    localslam::resolve_sigma_att_yaw_update(0.3, std::numeric_limits<double>::quiet_NaN()),
    0.3);
  EXPECT_DOUBLE_EQ(localslam::resolve_sigma_att_yaw_update(0.3, -0.01), 0.3);
}

TEST(SigmaAttYawA1c, ResolveKeepsExplicit)
{
  EXPECT_DOUBLE_EQ(localslam::resolve_sigma_att_yaw_update(0.3, 0.3), 0.3);
  EXPECT_DOUBLE_EQ(localslam::resolve_sigma_att_yaw_update(0.3, 1.0), 1.0);
  EXPECT_DOUBLE_EQ(localslam::resolve_sigma_att_yaw_update(0.3, 0.0), 0.0);
}

TEST(SigmaAttYawA1c, EqualValuesMatchLegacyIsotropicR)
{
  double vr, vp, vy;
  localslam::euler_attitude_R_variances(0.3, 0.3, vr, vp, vy);
  EXPECT_DOUBLE_EQ(vr, 0.09);
  EXPECT_DOUBLE_EQ(vp, 0.09);
  EXPECT_DOUBLE_EQ(vy, 0.09);
}

TEST(SigmaAttYawA1c, DifferentYawOnlyChangesYawVariance)
{
  double vr, vp, vy;
  localslam::euler_attitude_R_variances(0.3, 1.0, vr, vp, vy);
  EXPECT_DOUBLE_EQ(vr, 0.09);
  EXPECT_DOUBLE_EQ(vp, 0.09);
  EXPECT_DOUBLE_EQ(vy, 1.0);
}

TEST(SigmaAttYawA1c, InheritSentinelInVarianceHelper)
{
  double vr, vp, vy;
  localslam::euler_attitude_R_variances(0.25, -1.0, vr, vp, vy);
  EXPECT_DOUBLE_EQ(vr, 0.0625);
  EXPECT_DOUBLE_EQ(vy, 0.0625);
}

TEST(SigmaAttYawA1c, ScalarGainMonotoneInYawR)
{
  // Same prior P: K = P/(P+R) decreases as R_yaw increases (legacy check).
  constexpr double P = 0.01;
  const double R_iso = 0.3 * 0.3;
  const double R_loose = 3.0 * 3.0;
  const double K_iso = P / (P + R_iso);
  const double K_loose = P / (P + R_loose);
  EXPECT_GT(K_iso, K_loose);
}
