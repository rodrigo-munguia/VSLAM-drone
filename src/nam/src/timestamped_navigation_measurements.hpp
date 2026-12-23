#ifndef NAM_TIMESTAMPED_NAVIGATION_MEASUREMENTS_HPP
#define NAM_TIMESTAMPED_NAVIGATION_MEASUREMENTS_HPP

// Timestamped external navigation measurements (NAM-A2a.6b1 / A2a.6b2a).
//
// Acquisition timestamps alone are not observation identity — distinct types
// and sources may share a stamp. Explicit MeasurementIdentity supports
// bounded duplicate detection in NavigationMeasurementBuffer (A2a.6b2a).
// Chronological NavigationProcessor remains usable without buffering.

#include "nam_types.hpp"
#include "timestamp.hpp"

#include <armadillo>
#include <cstdint>
#include <optional>
#include <variant>

namespace nam
{

enum class NavigationMeasurementType
{
  Attitude = 0,
  PositionXy,
  PositionXyz,
  Altitude,
  VelocityWorld
};

// Observation identity: unique within a source for a processing session.
// (source_id, observation_id) together identify one physical observation.
// Timestamp equality alone is not identity.
struct MeasurementIdentity
{
  std::uint64_t source_id{0};
  std::uint64_t observation_id{0};

  bool operator==(const MeasurementIdentity & o) const
  {
    return source_id == o.source_id && observation_id == o.observation_id;
  }

  bool operator!=(const MeasurementIdentity & o) const { return !(*this == o); }
};

// Compatibility alias for A2a.6b1 single-field id usage (maps to observation_id).
using MeasurementId = std::uint64_t;

struct TimestampedAttitude
{
  Timestamp stamp{0};
  arma::vec::fixed<4> q_WB;  // scalar-first Hamilton
  std::optional<arma::mat::fixed<3, 3>> R_theta;  // rad², right-composed
  MeasurementIdentity identity{};
};

struct TimestampedPositionXy
{
  Timestamp stamp{0};
  arma::vec::fixed<2> z_xy;  // m ENU
  std::optional<arma::mat::fixed<2, 2>> R_xy;  // m²
  MeasurementIdentity identity{};
};

struct TimestampedPositionXyz
{
  Timestamp stamp{0};
  arma::vec::fixed<3> z_xyz;  // m ENU
  std::optional<arma::mat::fixed<3, 3>> R_xyz;  // m²
  MeasurementIdentity identity{};
};

struct TimestampedAltitude
{
  Timestamp stamp{0};
  double altitude{0.0};  // m, world Z
  std::optional<double> altitude_variance;  // m²
  MeasurementIdentity identity{};
};

struct TimestampedVelocityWorld
{
  Timestamp stamp{0};
  arma::vec::fixed<3> velocity;  // m/s ENU
  std::optional<arma::mat::fixed<3, 3>> R_v;  // m²/s²
  MeasurementIdentity identity{};
};

using TimestampedNavigationMeasurement = std::variant<
  TimestampedAttitude,
  TimestampedPositionXy,
  TimestampedPositionXyz,
  TimestampedAltitude,
  TimestampedVelocityWorld>;

inline Timestamp measurement_stamp(const TimestampedNavigationMeasurement & m)
{
  return std::visit([](const auto & x) { return x.stamp; }, m);
}

inline MeasurementIdentity measurement_identity(
  const TimestampedNavigationMeasurement & m)
{
  return std::visit([](const auto & x) { return x.identity; }, m);
}

inline NavigationMeasurementType measurement_type(
  const TimestampedNavigationMeasurement & m)
{
  if (std::holds_alternative<TimestampedAttitude>(m)) {
    return NavigationMeasurementType::Attitude;
  }
  if (std::holds_alternative<TimestampedPositionXy>(m)) {
    return NavigationMeasurementType::PositionXy;
  }
  if (std::holds_alternative<TimestampedPositionXyz>(m)) {
    return NavigationMeasurementType::PositionXyz;
  }
  if (std::holds_alternative<TimestampedAltitude>(m)) {
    return NavigationMeasurementType::Altitude;
  }
  return NavigationMeasurementType::VelocityWorld;
}

}  // namespace nam

#endif  // NAM_TIMESTAMPED_NAVIGATION_MEASUREMENTS_HPP
