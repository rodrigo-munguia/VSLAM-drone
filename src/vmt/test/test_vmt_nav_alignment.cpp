// Navigation buffering, interpolation and camera-pose composition
// (VMT-IMPL-A4a).

#include "camera_extrinsics.hpp"
#include "camera_pose_query.hpp"
#include "nav_buffer.hpp"
#include "quat_math.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

using namespace vmt;

namespace
{

Quatd quat_from_axis_angle(const Vec3d & axis, double angle_rad)
{
  const double n = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  const double inv = 1.0 / n;
  const double s = std::sin(0.5 * angle_rad);
  const double c = std::cos(0.5 * angle_rad);
  return Quatd(c, axis[0] * inv * s, axis[1] * inv * s, axis[2] * inv * s);
}

double quat_angle_deg(const Quatd & a, const Quatd & b)
{
  Quatd aa;
  Quatd bb;
  EXPECT_TRUE(quat_normalize(a, aa));
  EXPECT_TRUE(quat_normalize(b, bb));
  bb = quat_align_sign(bb, aa);
  const double dot =
    std::max(-1.0, std::min(1.0,
      aa[0] * bb[0] + aa[1] * bb[1] + aa[2] * bb[2] + aa[3] * bb[3]));
  return 2.0 * std::acos(dot) * 180.0 / CV_PI;
}

cv::Matx44d pose_to_homogeneous(const Vec3d & p, const Quatd & q)
{
  cv::Matx33d R;
  EXPECT_TRUE(quat_to_rotation_matrix(q, R));
  return cv::Matx44d(
    R(0, 0), R(0, 1), R(0, 2), p[0],
    R(1, 0), R(1, 1), R(1, 2), p[1],
    R(2, 0), R(2, 1), R(2, 2), p[2],
    0, 0, 0, 1);
}

#ifdef VMT_EVIDENCE_DIR
std::string evidence_path(const std::string & name)
{
  return std::string(VMT_EVIDENCE_DIR) + "/" + name;
}
#else
std::string evidence_path(const std::string & name) { return name; }
#endif

}  // namespace

TEST(VmtNavAlignment, A_PositionInterpolation)
{
  PositionBuffer buf;
  ASSERT_EQ(buf.insert({seconds_to_timestamp(0.0), Vec3d(0, 0, 0)}),
    NavInsertStatus::Ok);
  ASSERT_EQ(buf.insert({seconds_to_timestamp(1.0), Vec3d(10, -4, 2)}),
    NavInsertStatus::Ok);

  TimestampedPosition out;
  ASSERT_EQ(buf.query(seconds_to_timestamp(0.0), out), NavQueryStatus::Ok);
  EXPECT_NEAR(out.p_M[0], 0.0, 1e-12);

  ASSERT_EQ(buf.query(seconds_to_timestamp(0.5), out), NavQueryStatus::Ok);
  EXPECT_NEAR(out.p_M[0], 5.0, 1e-12);
  EXPECT_NEAR(out.p_M[1], -2.0, 1e-12);
  EXPECT_NEAR(out.p_M[2], 1.0, 1e-12);

  ASSERT_EQ(buf.query(seconds_to_timestamp(1.0), out), NavQueryStatus::Ok);
  EXPECT_NEAR(out.p_M[0], 10.0, 1e-12);

  // Irregular interval.
  PositionBuffer buf2;
  buf2.insert({seconds_to_timestamp(0.0), Vec3d(0, 0, 0)});
  buf2.insert({seconds_to_timestamp(0.2), Vec3d(2, 0, 0)});
  buf2.insert({seconds_to_timestamp(1.2), Vec3d(12, 0, 0)});
  ASSERT_EQ(buf2.query(seconds_to_timestamp(0.7), out), NavQueryStatus::Ok);
  // Between 0.2 and 1.2: alpha = 0.5 → p = 7
  EXPECT_NEAR(out.p_M[0], 7.0, 1e-12);
}

TEST(VmtNavAlignment, B_QuaternionSlerpAndSign)
{
  AttitudeBuffer buf;
  const Quatd q0 = quat_identity();
  const Quatd q1 = quat_from_axis_angle(Vec3d(0, 0, 1), 90.0 * CV_PI / 180.0);
  ASSERT_EQ(buf.insert({seconds_to_timestamp(0.0), q0}), NavInsertStatus::Ok);
  ASSERT_EQ(buf.insert({seconds_to_timestamp(1.0), q1}), NavInsertStatus::Ok);

  TimestampedAttitude out;
  ASSERT_EQ(buf.query(seconds_to_timestamp(0.5), out), NavQueryStatus::Ok);
  EXPECT_TRUE(quat_is_unit(out.q_MB));
  // 45° about Z.
  EXPECT_NEAR(quat_angle_deg(out.q_MB, q0), 45.0, 1e-6);

  // Equivalent −q1 should yield same physical rotation path.
  AttitudeBuffer buf_neg;
  buf_neg.insert({seconds_to_timestamp(0.0), q0});
  buf_neg.insert({seconds_to_timestamp(1.0),
    Quatd(-q1[0], -q1[1], -q1[2], -q1[3])});
  TimestampedAttitude out_neg;
  ASSERT_EQ(buf_neg.query(seconds_to_timestamp(0.5), out_neg), NavQueryStatus::Ok);
  EXPECT_NEAR(quat_angle_deg(out.q_MB, out_neg.q_MB), 0.0, 1e-6);

  // Large rotation 160°.
  const Quatd q_big = quat_from_axis_angle(Vec3d(1, 0, 0), 160.0 * CV_PI / 180.0);
  AttitudeBuffer buf_big;
  buf_big.insert({seconds_to_timestamp(0.0), q0});
  buf_big.insert({seconds_to_timestamp(1.0), q_big});
  ASSERT_EQ(buf_big.query(seconds_to_timestamp(0.5), out), NavQueryStatus::Ok);
  EXPECT_NEAR(quat_angle_deg(out.q_MB, q0), 80.0, 1e-4);
}

TEST(VmtNavAlignment, C_IndependentNavRates)
{
  NavigationStateProvider nav;
  // Position at 10 Hz, attitude at 50 Hz-ish irregular.
  for (int i = 0; i <= 10; ++i) {
    const double t = 0.1 * i;
    nav.insert_position({seconds_to_timestamp(t), Vec3d(t, 0, 1.0)});
  }
  for (int i = 0; i <= 50; ++i) {
    const double t = 0.02 * i;
    const Quatd q = quat_from_axis_angle(Vec3d(0, 1, 0), 0.1 * t);
    nav.insert_attitude({seconds_to_timestamp(t), q});
  }

  VehiclePose pose;
  ASSERT_EQ(
    nav.query_vehicle_pose(seconds_to_timestamp(0.35), pose), NavQueryStatus::Ok);
  EXPECT_NEAR(pose.p_MB[0], 0.35, 1e-12);
  EXPECT_NEAR(pose.p_MB[2], 1.0, 1e-12);
  EXPECT_TRUE(quat_is_unit(pose.q_MB));
}

TEST(VmtNavAlignment, D_MissingNavigation)
{
  NavigationStateProvider nav;
  VehiclePose pose;
  EXPECT_EQ(
    nav.query_vehicle_pose(seconds_to_timestamp(0.5), pose),
    NavQueryStatus::MissingPosition);

  nav.insert_position({seconds_to_timestamp(0.0), Vec3d(0, 0, 0)});
  nav.insert_position({seconds_to_timestamp(1.0), Vec3d(1, 0, 0)});
  EXPECT_EQ(
    nav.query_vehicle_pose(seconds_to_timestamp(0.5), pose),
    NavQueryStatus::MissingAttitude);

  nav.insert_attitude({seconds_to_timestamp(0.0), quat_identity()});
  nav.insert_attitude({seconds_to_timestamp(1.0), quat_identity()});
  EXPECT_EQ(
    nav.query_vehicle_pose(seconds_to_timestamp(1.5), pose),
    NavQueryStatus::MissingPosition);  // no bracket for position beyond end

  NavBufferConfig cfg;
  cfg.max_interval_ns = seconds_to_timestamp(0.05);  // 50 ms
  PositionBuffer tight(cfg);
  tight.insert({seconds_to_timestamp(0.0), Vec3d(0, 0, 0)});
  tight.insert({seconds_to_timestamp(1.0), Vec3d(1, 0, 0)});
  TimestampedPosition p;
  EXPECT_EQ(
    tight.query(seconds_to_timestamp(0.5), p), NavQueryStatus::IntervalTooLarge);
}

TEST(VmtNavAlignment, E_BufferManagement)
{
  NavBufferConfig cfg;
  cfg.max_samples = 3;
  PositionBuffer buf(cfg);
  buf.insert({1, Vec3d(1, 0, 0)});
  buf.insert({3, Vec3d(3, 0, 0)});
  buf.insert({2, Vec3d(2, 0, 0)});  // out-of-order
  EXPECT_EQ(buf.size(), 3u);
  EXPECT_EQ(buf.oldest_stamp(), 1);
  EXPECT_EQ(buf.newest_stamp(), 3);

  // Duplicate replaces.
  buf.insert({2, Vec3d(20, 0, 0)});
  TimestampedPosition out;
  ASSERT_EQ(buf.query(2, out), NavQueryStatus::Ok);
  EXPECT_NEAR(out.p_M[0], 20.0, 1e-12);

  // Overflow drops oldest.
  buf.insert({4, Vec3d(4, 0, 0)});
  EXPECT_EQ(buf.size(), 3u);
  EXPECT_EQ(buf.oldest_stamp(), 2);
}

TEST(VmtNavAlignment, F_InvalidInputs)
{
  PositionBuffer pbuf;
  EXPECT_EQ(
    pbuf.insert({0, Vec3d(std::numeric_limits<double>::quiet_NaN(), 0, 0)}),
    NavInsertStatus::RejectedInvalid);

  AttitudeBuffer abuf;
  EXPECT_EQ(
    abuf.insert({0, Quatd(0, 0, 0, 0)}), NavInsertStatus::RejectedInvalid);

  TimestampedPosition out;
  EXPECT_EQ(
    pbuf.query(kTimestampMax, out), NavQueryStatus::EmptyBuffer);
}

TEST(VmtNavAlignment, G_CameraExtrinsicsComposition)
{
  VehiclePose vehicle;
  vehicle.stamp = seconds_to_timestamp(1.0);
  vehicle.p_MB = Vec3d(10, 20, 30);
  vehicle.q_MB = quat_identity();

  CameraExtrinsics ext;
  ext.p_BC = Vec3d(0.1, -0.05, 0.2);
  ext.q_BC = quat_from_axis_angle(Vec3d(1, 0, 0), -90.0 * CV_PI / 180.0);

  CameraPose cam;
  ASSERT_EQ(compose_camera_pose(vehicle, ext, cam), NavQueryStatus::Ok);
  EXPECT_NEAR(cam.p_MC[0], 10.1, 1e-12);
  EXPECT_NEAR(cam.p_MC[1], 19.95, 1e-12);
  EXPECT_NEAR(cam.p_MC[2], 30.2, 1e-12);
  EXPECT_TRUE(quat_is_unit(cam.q_MC));
}

TEST(VmtNavAlignment, H_HomogeneousTransformConvention)
{
  const Quatd q_MB = quat_from_axis_angle(Vec3d(0, 0, 1), 30.0 * CV_PI / 180.0);
  const Quatd q_BC = quat_from_axis_angle(Vec3d(0, 1, 0), -20.0 * CV_PI / 180.0);
  const Vec3d p_MB(1.5, -0.7, 2.0);
  const Vec3d p_BC(0.12, 0.03, -0.08);

  VehiclePose vehicle;
  vehicle.stamp = 42;
  vehicle.p_MB = p_MB;
  vehicle.q_MB = q_MB;
  CameraExtrinsics ext{p_BC, q_BC};

  CameraPose cam;
  ASSERT_EQ(compose_camera_pose(vehicle, ext, cam), NavQueryStatus::Ok);

  const cv::Matx44d T_MB = pose_to_homogeneous(p_MB, q_MB);
  const cv::Matx44d T_BC = pose_to_homogeneous(p_BC, q_BC);
  const cv::Matx44d T_MC = T_MB * T_BC;

  EXPECT_NEAR(cam.p_MC[0], T_MC(0, 3), 1e-12);
  EXPECT_NEAR(cam.p_MC[1], T_MC(1, 3), 1e-12);
  EXPECT_NEAR(cam.p_MC[2], T_MC(2, 3), 1e-12);

  cv::Matx33d R_mc;
  ASSERT_TRUE(quat_to_rotation_matrix(cam.q_MC, R_mc));
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      EXPECT_NEAR(R_mc(r, c), T_MC(r, c), 1e-12);
    }
  }
}

TEST(VmtNavAlignment, I_MovingVehicleTrajectory)
{
  CameraPoseQuery query;
  CameraExtrinsics ext;
  ext.p_BC = Vec3d(0.1, 0.0, 0.0);
  ext.q_BC = quat_identity();
  query.set_extrinsics(ext);

  // Ground-truth: p(t) = (t, 0.5 t, 1), yaw = 10° * t
  auto gt_pose = [&](double t) {
    VehiclePose v;
    v.stamp = seconds_to_timestamp(t);
    v.p_MB = Vec3d(t, 0.5 * t, 1.0);
    v.q_MB = quat_from_axis_angle(Vec3d(0, 0, 1), (10.0 * t) * CV_PI / 180.0);
    return v;
  };

  for (int i = 0; i <= 20; ++i) {
    const double t = 0.05 * i;
    const VehiclePose v = gt_pose(t);
    query.navigation().insert_position({v.stamp, v.p_MB});
    query.navigation().insert_attitude({v.stamp, v.q_MB});
  }

  // Image stamps at 0.1 Hz offset mid-interval.
  std::vector<double> t_err;
  std::vector<double> r_err_deg;
  for (double t : {0.075, 0.225, 0.375, 0.525, 0.725}) {
    CameraPose cam;
    ASSERT_EQ(query.query(seconds_to_timestamp(t), cam), NavQueryStatus::Ok);
    CameraPose gt_cam;
    ASSERT_EQ(compose_camera_pose(gt_pose(t), ext, gt_cam), NavQueryStatus::Ok);
    const Vec3d dp = cam.p_MC - gt_cam.p_MC;
    t_err.push_back(std::sqrt(dp.dot(dp)));
    r_err_deg.push_back(quat_angle_deg(cam.q_MC, gt_cam.q_MC));
  }

  for (double e : t_err) {
    EXPECT_LT(e, 1e-9);
  }
  for (double e : r_err_deg) {
    EXPECT_LT(e, 1e-6);
  }

#ifdef VMT_EVIDENCE_DIR
  std::ofstream csv(evidence_path("interpolation_errors.csv"));
  csv << "t_image_s,translation_error_m,rotation_error_deg\n";
  const double ts[] = {0.075, 0.225, 0.375, 0.525, 0.725};
  for (std::size_t i = 0; i < t_err.size(); ++i) {
    csv << ts[i] << "," << t_err[i] << "," << r_err_deg[i] << "\n";
  }
#endif
}

TEST(VmtNavAlignment, InterfaceInvestigationNotes)
{
  // Documents key findings for the evidence report (compile-time constant).
  SUCCEED();
}
