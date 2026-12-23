/**
 * NAM-A3.1b Gate B — CameraInfo mapping and calibration lifecycle.
 */

#include <gtest/gtest.h>

#include "camera_info_adapter.hpp"
#include "camera_model.hpp"
#include "visual_measurements.hpp"

using nam::CalibrationLifecycle;
using nam::CalibrationLifecycleState;
using nam::CameraImageDomain;
using nam::CameraInfoMapResult;
using nam::apply_camera_info_to_lifecycle;
using nam::make_default_slam_payload_camera_model;
using nam::map_camera_info_to_model;
using nam::project_camera_point;

namespace
{

sensor_msgs::msg::CameraInfo make_info(
  int w, int h, double fx, double fy, double cx, double cy,
  const std::vector<double> & d, const std::string & model = "plumb_bob")
{
  sensor_msgs::msg::CameraInfo msg;
  msg.width = static_cast<uint32_t>(w);
  msg.height = static_cast<uint32_t>(h);
  msg.distortion_model = model;
  msg.header.frame_id = "payload_camera_optical";
  msg.k = {fx, 0, cx, 0, fy, cy, 0, 0, 1};
  msg.d = d;
  msg.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  msg.p = {fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0};
  return msg;
}

}  // namespace

TEST(NamA31bGateB, ValidZeroAndNonzeroRaw)
{
  const auto ext = make_default_slam_payload_camera_model().extrinsics;
  auto z = make_info(400, 240, 200, 200, 199.5, 119.5, {});
  auto m = map_camera_info_to_model(z, CameraImageDomain::Raw, ext);
  ASSERT_TRUE(m.ok) << m.error;
  EXPECT_EQ(m.model.intrinsics.distortion_k(0), 0.0);

  auto d = make_info(400, 240, 200, 200, 200, 120, {0.02921, -0.00504, 0, 0, 0});
  auto md = map_camera_info_to_model(d, CameraImageDomain::Raw, ext);
  ASSERT_TRUE(md.ok) << md.error;
  EXPECT_NEAR(md.model.intrinsics.distortion_k(0), 0.02921, 0.0);
  EXPECT_TRUE(md.model.radial_domain.valid);
  EXPECT_TRUE(nam::camera_model_covers_full_image(md.model));
}

TEST(NamA31bGateB, RejectUnsupportedCoeffsAndSkew)
{
  const auto ext = make_default_slam_payload_camera_model().extrinsics;
  auto p1 = make_info(400, 240, 200, 200, 200, 120, {0.01, 0.0, 1e-4, 0, 0});
  EXPECT_FALSE(map_camera_info_to_model(p1, CameraImageDomain::Raw, ext).ok);

  auto skew = make_info(400, 240, 200, 200, 200, 120, {0, 0, 0, 0, 0});
  skew.k[1] = 0.05 * 200;
  EXPECT_FALSE(map_camera_info_to_model(skew, CameraImageDomain::Raw, ext).ok);

  auto bad_model = make_info(400, 240, 200, 200, 200, 120, {0, 0}, "equidistant");
  EXPECT_FALSE(map_camera_info_to_model(bad_model, CameraImageDomain::Raw, ext).ok);
}

TEST(NamA31bGateB, RectifiedUsesPAndZeroD)
{
  const auto ext = make_default_slam_payload_camera_model().extrinsics;
  auto msg = make_info(400, 240, 180, 190, 195, 110, {0.1, 0.0, 0, 0, 0});
  // Raw D nonzero but rectified path requires D≈0 → reject
  EXPECT_FALSE(map_camera_info_to_model(msg, CameraImageDomain::Rectified, ext).ok);

  msg.d = {0, 0, 0, 0, 0};
  msg.p = {210, 0, 198, 0, 0, 205, 118, 0, 0, 0, 1, 0};
  auto m = map_camera_info_to_model(msg, CameraImageDomain::Rectified, ext);
  ASSERT_TRUE(m.ok) << m.error;
  EXPECT_NEAR(m.model.intrinsics.fx, 210.0, 0.0);
  EXPECT_NEAR(m.model.intrinsics.distortion_k(0), 0.0, 0.0);
}

TEST(NamA31bGateB, RejectStereoTxAndNonIdentityR)
{
  const auto ext = make_default_slam_payload_camera_model().extrinsics;
  auto msg = make_info(400, 240, 200, 200, 200, 120, {});
  msg.p[3] = 0.12;  // Tx
  EXPECT_FALSE(map_camera_info_to_model(msg, CameraImageDomain::Rectified, ext).ok);

  msg.p[3] = 0;
  msg.r[0] = 0.0;  // non-identity
  EXPECT_FALSE(map_camera_info_to_model(msg, CameraImageDomain::Rectified, ext).ok);
}

TEST(NamA31bGateB, RestrictedDomainRejectedOperationally)
{
  const auto ext = make_default_slam_payload_camera_model().extrinsics;
  // F5-like poor condition: k1=-0.8, k2=-0.5 — may have valid core branch but
  // not cover full image.
  auto msg = make_info(400, 240, 200, 200, 200, 120, {-0.8, -0.5, 0, 0, 0});
  auto m = map_camera_info_to_model(msg, CameraImageDomain::Raw, ext);
  EXPECT_FALSE(m.ok);
}

TEST(NamA31bGateB, LifecycleIdenticalAndMaterialChange)
{
  const auto ext = make_default_slam_payload_camera_model().extrinsics;
  CalibrationLifecycle life;
  auto msg = make_info(400, 240, 200, 200, 200, 120, {-0.18, 0.04, 0, 0, 0});
  ASSERT_TRUE(apply_camera_info_to_lifecycle(life, msg, CameraImageDomain::Raw, ext));
  EXPECT_EQ(life.state, CalibrationLifecycleState::Valid);
  const auto gen0 = life.calibration.generation;
  ASSERT_TRUE(apply_camera_info_to_lifecycle(life, msg, CameraImageDomain::Raw, ext));
  EXPECT_EQ(life.calibration.generation, gen0);
  EXPECT_GT(life.identical_repeat_count, 0u);

  msg.k[0] = 205.0;
  msg.p[0] = 205.0;
  ASSERT_TRUE(apply_camera_info_to_lifecycle(life, msg, CameraImageDomain::Raw, ext));
  EXPECT_NE(life.calibration.generation, gen0);
}

TEST(NamA32GateP, InvalidCalibrationFailClosedThenRestoreNewGeneration)
{
  const auto ext = make_default_slam_payload_camera_model().extrinsics;
  CalibrationLifecycle life;
  auto valid = make_info(400, 240, 200, 200, 200, 120, {-0.18, 0.04, 0, 0, 0});
  ASSERT_TRUE(apply_camera_info_to_lifecycle(life, valid, CameraImageDomain::Raw, ext));
  const auto gen0 = life.calibration.generation;

  auto bad = valid;
  bad.d = {-0.18, 0.04, 0.02, 0, 0};  // p1 unsupported
  EXPECT_FALSE(apply_camera_info_to_lifecycle(life, bad, CameraImageDomain::Raw, ext));
  EXPECT_EQ(life.state, CalibrationLifecycleState::Invalid);
  EXPECT_EQ(life.invalid_count, 1u);

  // Restore identical content while Invalid → still new generation (not repeat).
  ASSERT_TRUE(apply_camera_info_to_lifecycle(life, valid, CameraImageDomain::Raw, ext));
  EXPECT_EQ(life.state, CalibrationLifecycleState::Valid);
  EXPECT_NE(life.calibration.generation, gen0);
}

TEST(NamA31bGateB, CachedDomainUsedByProjection)
{
  const auto ext = make_default_slam_payload_camera_model().extrinsics;
  auto msg = make_info(400, 240, 200, 210, 195, 125, {-0.25, 0.05, 0, 0, 0});
  auto m = map_camera_info_to_model(msg, CameraImageDomain::Raw, ext);
  ASSERT_TRUE(m.ok) << m.error;
  ASSERT_TRUE(m.model.radial_domain.valid);
  nam::LandmarkProjection proj;
  ASSERT_TRUE(project_camera_point(
    arma::vec::fixed<3>({0.5, -0.3, 5.0}), m.model.intrinsics, m.model.min_depth_m, proj));
}
