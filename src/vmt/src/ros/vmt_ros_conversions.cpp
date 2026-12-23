#include "ros/vmt_ros_conversions.hpp"

#include "quat_math.hpp"

#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <cmath>
#include <cstdint>

namespace vmt
{
namespace
{

constexpr std::int64_t kNsPerSec = 1000000000LL;

RosConversionResult make_result(RosConversionStatus s)
{
  RosConversionResult r;
  r.status = s;
  return r;
}

RosConversionStatus check_header(
  const std_msgs::msg::Header & header,
  const std::string & expected_frame,
  EmptyFramePolicy empty_policy,
  Timestamp & stamp)
{
  const auto s = stamp_from_ros(header.stamp);
  if (!s.has_value()) {
    return RosConversionStatus::InvalidStamp;
  }
  if (!frame_matches(header.frame_id, expected_frame, empty_policy)) {
    return RosConversionStatus::FrameMismatch;
  }
  stamp = *s;
  return RosConversionStatus::Ok;
}

bool nearly_equal(double a, double b, double eps)
{
  return std::fabs(a - b) <= eps;
}

bool supported_distortion_model(const std::string & model)
{
  return model.empty() || model == "plumb_bob" || model == "rational_polynomial";
}

}  // namespace

const char * to_string(RosConversionStatus status)
{
  switch (status) {
    case RosConversionStatus::Ok: return "ok";
    case RosConversionStatus::InvalidStamp: return "invalid_stamp";
    case RosConversionStatus::FrameMismatch: return "frame_mismatch";
    case RosConversionStatus::OrientationUnavailable:
      return "orientation_unavailable";
    case RosConversionStatus::InvalidQuaternion: return "invalid_quaternion";
    case RosConversionStatus::NonFinite: return "non_finite";
    case RosConversionStatus::UnsupportedEncoding: return "unsupported_encoding";
    case RosConversionStatus::UnsupportedDistortion:
      return "unsupported_distortion";
    case RosConversionStatus::InvalidIntrinsics: return "invalid_intrinsics";
    case RosConversionStatus::SizeMismatch: return "size_mismatch";
    case RosConversionStatus::EmptyImage: return "empty_image";
  }
  return "unknown";
}

std::optional<Timestamp> stamp_from_ros(const builtin_interfaces::msg::Time & t)
{
  if (t.nanosec >= static_cast<std::uint32_t>(kNsPerSec)) {
    return std::nullopt;
  }
  const Timestamp ns =
    static_cast<Timestamp>(t.sec) * kNsPerSec +
    static_cast<Timestamp>(t.nanosec);
  if (!timestamp_in_domain(ns)) {
    return std::nullopt;
  }
  return ns;
}

bool frame_matches(
  const std::string & actual,
  const std::string & expected,
  EmptyFramePolicy policy)
{
  if (actual.empty()) {
    return policy == EmptyFramePolicy::Allow;
  }
  if (expected.empty()) {
    return true;
  }
  return actual == expected;
}

bool quat_from_ros_xyzw(
  double x, double y, double z, double w, Quatd & q_out)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
    !std::isfinite(w))
  {
    return false;
  }
  Quatd q(w, x, y, z);  // scalar-first
  return quat_normalize(q, q_out);
}

RosConversionResult attitude_from_imu(
  const sensor_msgs::msg::Imu & msg,
  const RosAdapterFrameConfig & frames,
  TimestampedAttitude & out)
{
  Timestamp stamp = 0;
  const RosConversionStatus st = check_header(
    msg.header, frames.expected_body_frame, frames.empty_frame_policy, stamp);
  if (st != RosConversionStatus::Ok) {
    return make_result(st);
  }
  // REP-145: orientation_covariance[0] == -1 → orientation unavailable.
  if (msg.orientation_covariance[0] == -1.0) {
    return make_result(RosConversionStatus::OrientationUnavailable);
  }
  Quatd q;
  if (!quat_from_ros_xyzw(
      msg.orientation.x, msg.orientation.y, msg.orientation.z,
      msg.orientation.w, q))
  {
    return make_result(RosConversionStatus::InvalidQuaternion);
  }
  // Angular velocity / linear acceleration intentionally ignored.
  out.stamp = stamp;
  out.q_MB = q;
  return make_result(RosConversionStatus::Ok);
}

RosConversionResult position_xyz_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const RosAdapterFrameConfig & frames,
  TimestampedPosition & out,
  double vertical_reference_offset_m)
{
  Timestamp stamp = 0;
  const RosConversionStatus st = check_header(
    msg.header, frames.expected_map_frame, frames.empty_frame_policy, stamp);
  if (st != RosConversionStatus::Ok) {
    return make_result(st);
  }
  if (!std::isfinite(msg.point.x) || !std::isfinite(msg.point.y) ||
    !std::isfinite(msg.point.z) || !std::isfinite(vertical_reference_offset_m))
  {
    return make_result(RosConversionStatus::NonFinite);
  }
  out.stamp = stamp;
  out.p_M = Vec3d(
    msg.point.x, msg.point.y, msg.point.z - vertical_reference_offset_m);
  return make_result(RosConversionStatus::Ok);
}

RosConversionResult position_xy_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const RosAdapterFrameConfig & frames,
  Timestamp & stamp_out,
  double & x_out,
  double & y_out)
{
  Timestamp stamp = 0;
  const RosConversionStatus st = check_header(
    msg.header, frames.expected_map_frame, frames.empty_frame_policy, stamp);
  if (st != RosConversionStatus::Ok) {
    return make_result(st);
  }
  if (!std::isfinite(msg.point.x) || !std::isfinite(msg.point.y)) {
    return make_result(RosConversionStatus::NonFinite);
  }
  stamp_out = stamp;
  x_out = msg.point.x;
  y_out = msg.point.y;
  return make_result(RosConversionStatus::Ok);
}

RosConversionResult altitude_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const RosAdapterFrameConfig & frames,
  Timestamp & stamp_out,
  double & z_out)
{
  Timestamp stamp = 0;
  const RosConversionStatus st = check_header(
    msg.header, frames.expected_map_frame, frames.empty_frame_policy, stamp);
  if (st != RosConversionStatus::Ok) {
    return make_result(st);
  }
  if (!std::isfinite(msg.point.z)) {
    return make_result(RosConversionStatus::NonFinite);
  }
  stamp_out = stamp;
  z_out = msg.point.z;
  return make_result(RosConversionStatus::Ok);
}

RosConversionResult image_from_msg(
  const sensor_msgs::msg::Image & msg,
  const RosAdapterFrameConfig & frames,
  cv::Mat & image_out,
  Timestamp & stamp_out)
{
  Timestamp stamp = 0;
  const RosConversionStatus st = check_header(
    msg.header, frames.expected_optical_frame, frames.empty_frame_policy,
    stamp);
  if (st != RosConversionStatus::Ok) {
    return make_result(st);
  }
  if (msg.width == 0 || msg.height == 0 || msg.data.empty()) {
    return make_result(RosConversionStatus::EmptyImage);
  }

  const std::string & enc = msg.encoding;
  try {
    cv_bridge::CvImageConstPtr bridged;
    if (enc == sensor_msgs::image_encodings::MONO8) {
      bridged = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8);
      image_out = bridged->image.clone();
    } else if (enc == sensor_msgs::image_encodings::BGR8) {
      bridged = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
      image_out = bridged->image.clone();
    } else if (enc == sensor_msgs::image_encodings::RGB8) {
      bridged = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
      image_out = bridged->image.clone();
    } else {
      return make_result(RosConversionStatus::UnsupportedEncoding);
    }
  } catch (const cv_bridge::Exception &) {
    return make_result(RosConversionStatus::UnsupportedEncoding);
  }

  if (image_out.empty()) {
    return make_result(RosConversionStatus::EmptyImage);
  }
  stamp_out = stamp;
  return make_result(RosConversionStatus::Ok);
}

RosConversionResult camera_info_from_msg(
  const sensor_msgs::msg::CameraInfo & msg,
  const RosAdapterFrameConfig & frames,
  CameraCalibration & calib_out,
  Timestamp & stamp_out)
{
  Timestamp stamp = 0;
  const RosConversionStatus st = check_header(
    msg.header, frames.expected_optical_frame, frames.empty_frame_policy,
    stamp);
  if (st != RosConversionStatus::Ok) {
    return make_result(st);
  }
  if (msg.width < 1 || msg.height < 1) {
    return make_result(RosConversionStatus::InvalidIntrinsics);
  }
  if ((msg.binning_x != 0 && msg.binning_x != 1) ||
    (msg.binning_y != 0 && msg.binning_y != 1))
  {
    return make_result(RosConversionStatus::InvalidIntrinsics);
  }
  const auto & roi = msg.roi;
  const bool roi_full =
    (roi.x_offset == 0 && roi.y_offset == 0) &&
    ((roi.width == 0 && roi.height == 0) ||
     (roi.width == msg.width && roi.height == msg.height));
  if (!roi_full) {
    return make_result(RosConversionStatus::InvalidIntrinsics);
  }

  const std::string model = msg.distortion_model;
  if (model == "equidistant" || model == "fisheye") {
    return make_result(RosConversionStatus::UnsupportedDistortion);
  }
  if (!supported_distortion_model(model)) {
    return make_result(RosConversionStatus::UnsupportedDistortion);
  }
  if (msg.k.size() < 9) {
    return make_result(RosConversionStatus::InvalidIntrinsics);
  }
  const double fx = msg.k[0];
  const double fy = msg.k[4];
  const double cx = msg.k[2];
  const double cy = msg.k[5];
  const double skew = msg.k[1];
  if (!(std::isfinite(fx) && std::isfinite(fy) && std::isfinite(cx) &&
      std::isfinite(cy) && std::isfinite(skew)) ||
    !(fx > 0.0) || !(fy > 0.0))
  {
    return make_result(RosConversionStatus::InvalidIntrinsics);
  }
  if (!nearly_equal(skew, 0.0, 1e-9) ||
    !nearly_equal(msg.k[3], 0.0, 1e-9) ||
    !nearly_equal(msg.k[6], 0.0, 1e-9) ||
    !nearly_equal(msg.k[7], 0.0, 1e-9) ||
    !nearly_equal(msg.k[8], 1.0, 1e-6))
  {
    return make_result(RosConversionStatus::InvalidIntrinsics);
  }

  CameraCalibration calib;
  calib.K = cv::Matx33d(fx, 0, cx, 0, fy, cy, 0, 0, 1);
  calib.image_width = static_cast<int>(msg.width);
  calib.image_height = static_cast<int>(msg.height);
  calib.dist_coeffs.assign(msg.d.begin(), msg.d.end());

  bool all_zero = true;
  for (double c : calib.dist_coeffs) {
    if (!std::isfinite(c)) {
      return make_result(RosConversionStatus::NonFinite);
    }
    if (std::abs(c) > 0.0) {
      all_zero = false;
    }
  }
  if (calib.dist_coeffs.empty() || all_zero) {
    calib.distortion_model = DistortionModel::None;
    calib.dist_coeffs.clear();
  } else {
    calib.distortion_model = DistortionModel::PinholeRadTan;
    const std::size_t n = calib.dist_coeffs.size();
    if (!(n == 4 || n == 5 || n == 8 || n == 12 || n == 14)) {
      return make_result(RosConversionStatus::UnsupportedDistortion);
    }
  }

  std::string err;
  if (!validate_camera_calibration(calib, &err)) {
    return make_result(RosConversionStatus::InvalidIntrinsics);
  }
  calib_out = calib;
  stamp_out = stamp;
  return make_result(RosConversionStatus::Ok);
}

RosConversionResult extrinsics_from_transform(
  const geometry_msgs::msg::Transform & tf,
  CameraExtrinsics & out)
{
  if (!std::isfinite(tf.translation.x) || !std::isfinite(tf.translation.y) ||
    !std::isfinite(tf.translation.z))
  {
    return make_result(RosConversionStatus::NonFinite);
  }
  Quatd q;
  if (!quat_from_ros_xyzw(
      tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w, q))
  {
    return make_result(RosConversionStatus::InvalidQuaternion);
  }
  CameraExtrinsics ext;
  ext.p_BC = Vec3d(tf.translation.x, tf.translation.y, tf.translation.z);
  ext.q_BC = q;
  std::string err;
  if (!validate_camera_extrinsics(ext, &err)) {
    return make_result(RosConversionStatus::InvalidQuaternion);
  }
  out = ext;
  return make_result(RosConversionStatus::Ok);
}

bool calibrations_compatible(
  const CameraCalibration & a,
  const CameraCalibration & b,
  double eps)
{
  if (a.image_width != b.image_width || a.image_height != b.image_height) {
    return false;
  }
  if (a.distortion_model != b.distortion_model) {
    return false;
  }
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      if (!nearly_equal(a.K(r, c), b.K(r, c), eps)) {
        return false;
      }
    }
  }
  if (a.dist_coeffs.size() != b.dist_coeffs.size()) {
    return false;
  }
  for (std::size_t i = 0; i < a.dist_coeffs.size(); ++i) {
    if (!nearly_equal(a.dist_coeffs[i], b.dist_coeffs[i], eps)) {
      return false;
    }
  }
  return true;
}

}  // namespace vmt
