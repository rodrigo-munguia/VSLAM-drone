#include "nam_ros_conversions.hpp"

#include "ahrs_compatibility.hpp"
#include "quaternion_math.hpp"
#include "timestamp.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace nam
{

namespace
{

constexpr std::int64_t kNsPerSec = 1000000000LL;

// Beyond this |pitch| the ZYX rate map is near gimbal lock; message RPY
// covariance is then not trusted and the configured R is used instead.
constexpr double kMaxPitchForMessageCovarianceRad = 1.5;  // ~86 deg

bool finite3(double a, double b, double c)
{
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

// Shared stamp + frame gate. Returns Ok and fills `stamp`.
ConversionStatus check_header(
  const std_msgs::msg::Header & header, const std::string & expected_frame,
  EmptyFramePolicy empty_policy, Timestamp & stamp)
{
  const auto s = stamp_from_ros(header.stamp);
  if (!s.has_value()) {
    return ConversionStatus::InvalidStamp;
  }
  if (!frame_matches(header.frame_id, expected_frame, empty_policy)) {
    return ConversionStatus::FrameMismatch;
  }
  stamp = *s;
  return ConversionStatus::Ok;
}

ConversionResult make_result(ConversionStatus s)
{
  ConversionResult r;
  r.status = s;
  return r;
}

}  // namespace

const char * to_string(ConversionStatus s)
{
  switch (s) {
    case ConversionStatus::Ok: return "ok";
    case ConversionStatus::InvalidStamp: return "invalid_stamp";
    case ConversionStatus::FrameMismatch: return "frame_mismatch";
    case ConversionStatus::OrientationUnavailable: return "orientation_unavailable";
    case ConversionStatus::InvalidQuaternion: return "invalid_quaternion";
    case ConversionStatus::NonFinite: return "non_finite";
  }
  return "unknown";
}

std::optional<Timestamp> stamp_from_ros(const builtin_interfaces::msg::Time & t)
{
  if (t.nanosec >= static_cast<std::uint32_t>(kNsPerSec)) {
    return std::nullopt;
  }
  // int32 sec * 1e9 fits comfortably in int64 (|.| < 2.2e18).
  const Timestamp ns =
    static_cast<Timestamp>(t.sec) * kNsPerSec + static_cast<Timestamp>(t.nanosec);
  if (!timestamp_in_domain(ns)) {
    return std::nullopt;
  }
  return ns;
}

std::optional<builtin_interfaces::msg::Time> stamp_to_ros(Timestamp t)
{
  if (!timestamp_in_domain(t)) {
    return std::nullopt;
  }
  Timestamp sec = t / kNsPerSec;
  Timestamp rem = t % kNsPerSec;
  if (rem < 0) {  // floor division
    rem += kNsPerSec;
    sec -= 1;
  }
  if (sec < std::numeric_limits<std::int32_t>::min() ||
    sec > std::numeric_limits<std::int32_t>::max())
  {
    return std::nullopt;
  }
  builtin_interfaces::msg::Time out;
  out.sec = static_cast<std::int32_t>(sec);
  out.nanosec = static_cast<std::uint32_t>(rem);
  return out;
}

bool frame_matches(
  const std::string & actual, const std::string & expected, EmptyFramePolicy policy)
{
  if (actual.empty()) {
    return policy == EmptyFramePolicy::AllowEmpty;
  }
  return actual == expected;
}

MeasurementIdentity make_identity(std::uint64_t source_id, Timestamp stamp)
{
  return MeasurementIdentity{source_id, static_cast<std::uint64_t>(stamp)};
}

bool valid_covariance3(const double * c, arma::mat::fixed<3, 3> & out)
{
  arma::mat::fixed<3, 3> M;
  for (int r = 0; r < 3; ++r) {
    for (int k = 0; k < 3; ++k) {
      const double v = c[3 * r + k];
      if (!std::isfinite(v)) {
        return false;
      }
      M(r, k) = v;
    }
  }
  const double scale = std::max(1.0, arma::abs(M).max());
  for (int r = 0; r < 3; ++r) {
    for (int k = r + 1; k < 3; ++k) {
      if (std::abs(M(r, k) - M(k, r)) > 1e-9 * scale) {
        return false;
      }
    }
  }
  M = 0.5 * (M + M.t());
  arma::vec eig;
  if (!arma::eig_sym(eig, arma::mat(M))) {
    return false;
  }
  if (!(eig.min() > 0.0)) {
    return false;
  }
  out = M;
  return true;
}

ConversionResult attitude_from_imu(
  const sensor_msgs::msg::Imu & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedAttitude & out)
{
  Timestamp stamp = 0;
  ConversionStatus st = check_header(
    msg.header, adapter.body_frame_id, adapter.empty_frame_policy, stamp);
  if (st != ConversionStatus::Ok) {
    return make_result(st);
  }
  // REP-145: orientation_covariance[0] == -1 means no orientation estimate.
  if (msg.orientation_covariance[0] == -1.0) {
    return make_result(ConversionStatus::OrientationUnavailable);
  }
  const auto & o = msg.orientation;
  if (!std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.z) ||
    !std::isfinite(o.w))
  {
    return make_result(ConversionStatus::NonFinite);
  }
  arma::vec::fixed<4> q;
  if (!quaternion_from_ros_xyzw(o.x, o.y, o.z, o.w, q)) {
    return make_result(ConversionStatus::InvalidQuaternion);
  }

  ConversionResult res = make_result(ConversionStatus::Ok);
  arma::mat::fixed<3, 3> R_theta = config.default_attitude_R_theta();

  if (adapter.covariance_policy == CovariancePolicy::Message) {
    bool used = false;
    arma::mat::fixed<3, 3> R_rpy;
    arma::mat::fixed<3, 3> R_WB;
    if (valid_covariance3(msg.orientation_covariance.data(), R_rpy) &&
      rotation_matrix_WB(q, R_WB))
    {
      // ZYX: R = Rz(yaw) Ry(pitch) Rx(roll).
      const double pitch = std::asin(std::max(-1.0, std::min(1.0, -R_WB(2, 0))));
      if (std::abs(pitch) < kMaxPitchForMessageCovarianceRad) {
        const double roll = std::atan2(R_WB(2, 1), R_WB(2, 2));
        const double yaw = std::atan2(R_WB(1, 0), R_WB(0, 0));
        arma::mat::fixed<3, 3> R_local;
        if (local_angular_covariance_from_ros_rpy(roll, pitch, yaw, R_rpy, R_local)) {
          R_theta = R_local;
          used = true;
        }
      }
    }
    res.message_covariance_used = used;
    res.message_covariance_fallback = !used;
  }

  out.stamp = stamp;
  out.q_WB = q;
  out.R_theta = R_theta;
  out.identity = make_identity(kSourceAttitude, stamp);
  return res;
}

ConversionResult position_xy_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedPositionXy & out)
{
  Timestamp stamp = 0;
  const ConversionStatus st = check_header(
    msg.header, adapter.world_frame_id, adapter.empty_frame_policy, stamp);
  if (st != ConversionStatus::Ok) {
    return make_result(st);
  }
  if (!std::isfinite(msg.point.x) || !std::isfinite(msg.point.y)) {
    return make_result(ConversionStatus::NonFinite);
  }
  out.stamp = stamp;
  out.z_xy = arma::vec::fixed<2>({msg.point.x, msg.point.y});  // z ignored
  out.R_xy = config.default_position_R_xy();
  out.identity = make_identity(kSourcePositionXy, stamp);
  return make_result(ConversionStatus::Ok);
}

ConversionResult position_xyz_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedPositionXyz & out)
{
  Timestamp stamp = 0;
  const ConversionStatus st = check_header(
    msg.header, adapter.world_frame_id, adapter.empty_frame_policy, stamp);
  if (st != ConversionStatus::Ok) {
    return make_result(st);
  }
  if (!finite3(msg.point.x, msg.point.y, msg.point.z)) {
    return make_result(ConversionStatus::NonFinite);
  }
  out.stamp = stamp;
  out.z_xyz = arma::vec::fixed<3>({msg.point.x, msg.point.y, msg.point.z});
  out.R_xyz = config.default_position_R_xyz();
  out.identity = make_identity(kSourcePositionXyz, stamp);
  return make_result(ConversionStatus::Ok);
}

ConversionResult altitude_from_point(
  const geometry_msgs::msg::PointStamped & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedAltitude & out)
{
  Timestamp stamp = 0;
  const ConversionStatus st = check_header(
    msg.header, adapter.world_frame_id, adapter.empty_frame_policy, stamp);
  if (st != ConversionStatus::Ok) {
    return make_result(st);
  }
  if (!std::isfinite(msg.point.z)) {
    return make_result(ConversionStatus::NonFinite);
  }
  out.stamp = stamp;
  out.altitude = msg.point.z;
  out.altitude_variance = config.default_altitude_variance();
  out.identity = make_identity(kSourceAltitude, stamp);
  return make_result(ConversionStatus::Ok);
}

#ifdef NAM_HAVE_MAVROS
ConversionResult altitude_from_mavros(
  const mavros_msgs::msg::Altitude & msg,
  const NamConfig & config, const NamRosAdapterConfig & /*adapter*/,
  TimestampedAltitude & out)
{
  const auto s = stamp_from_ros(msg.header.stamp);
  if (!s.has_value()) {
    return make_result(ConversionStatus::InvalidStamp);
  }
  if (!std::isfinite(msg.relative)) {
    return make_result(ConversionStatus::NonFinite);
  }
  out.stamp = *s;
  out.altitude = static_cast<double>(msg.relative);
  out.altitude_variance = config.default_altitude_variance();
  out.identity = make_identity(kSourceAltitude, *s);
  return make_result(ConversionStatus::Ok);
}
#endif

ConversionResult velocity_world_from_twist(
  const geometry_msgs::msg::TwistWithCovarianceStamped & msg,
  const NamConfig & config, const NamRosAdapterConfig & adapter,
  TimestampedVelocityWorld & out)
{
  Timestamp stamp = 0;
  const ConversionStatus st = check_header(
    msg.header, adapter.world_frame_id, adapter.empty_frame_policy, stamp);
  if (st != ConversionStatus::Ok) {
    return make_result(st);
  }
  const auto & l = msg.twist.twist.linear;
  if (!finite3(l.x, l.y, l.z)) {
    return make_result(ConversionStatus::NonFinite);
  }

  ConversionResult res = make_result(ConversionStatus::Ok);
  arma::mat::fixed<3, 3> R_v = config.default_velocity_R_v();
  if (adapter.covariance_policy == CovariancePolicy::Message) {
    // Linear block of the row-major 6x6 (x y z rx ry rz).
    double block[9];
    const auto & c = msg.twist.covariance;
    for (int r = 0; r < 3; ++r) {
      for (int k = 0; k < 3; ++k) {
        block[3 * r + k] = c[6 * r + k];
      }
    }
    arma::mat::fixed<3, 3> R_msg;
    if (valid_covariance3(block, R_msg)) {
      R_v = R_msg;
      res.message_covariance_used = true;
    } else {
      res.message_covariance_fallback = true;
    }
  }

  out.stamp = stamp;
  out.velocity = arma::vec::fixed<3>({l.x, l.y, l.z});
  out.R_v = R_v;
  out.identity = make_identity(kSourceVelocityWorld, stamp);
  return res;
}

}  // namespace nam
