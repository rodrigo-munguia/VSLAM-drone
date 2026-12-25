#ifndef LOCALSLAM_ATTITUDE_REPRESENTATION_HPP
#define LOCALSLAM_ATTITUDE_REPRESENTATION_HPP

// LSLAM-QUAT-A2: attitude representation configuration and state-layout helpers.
//
// Quaternion is the production default. Euler remains a supported explicit
// alternative. Unknown values are rejected; there is no silent fallback.
//
// State layouts (robot block size 13; landmarks from index 13):
//   Euler:      [unused | φ θ ψ | ω_b | p_n | v_b]
//   Quaternion: [qw qx qy qz | ω_b | p_n | v_b]
//
// Subsequent representation-dependent code should read attitude via the
// accessors below (or the named index constants) rather than hard-coding
// Euler indices 1–3 when operating in quaternion mode. Shared non-attitude
// indices (ω, p, v, landmarks) are identical for both representations.

#include "parameters.hpp"

#include <armadillo>
#include <stdexcept>
#include <string>

namespace localslam
{

enum class AttitudeRepresentation
{
  Euler,
  Quaternion
};

/** Robot-state dimension shared by both representations. */
constexpr int kRobotStateSize = 13;
/** First landmark component index (unchanged across representations). */
constexpr int kLandmarkStartIndex = 13;

namespace state_idx
{
// Shared non-attitude indices
constexpr int kOmegaX = 4;
constexpr int kOmegaY = 5;
constexpr int kOmegaZ = 6;
constexpr int kPosX = 7;
constexpr int kPosY = 8;
constexpr int kPosZ = 9;
constexpr int kVelX = 10;
constexpr int kVelY = 11;
constexpr int kVelZ = 12;

// Euler attitude (indices 1–3); index 0 unused compatibility slot
constexpr int kEulerUnused = 0;
constexpr int kEulerRoll = 1;
constexpr int kEulerPitch = 2;
constexpr int kEulerYaw = 3;

// Quaternion attitude WXYZ in indices 0–3
constexpr int kQuatW = 0;
constexpr int kQuatX = 1;
constexpr int kQuatY = 2;
constexpr int kQuatZ = 3;
}  // namespace state_idx

/**
 * LSLAM-QUAT-A7b readiness gate (held open after A8 validation).
 * Quaternion is the production default; Euler remains selectable.
 */
inline constexpr bool kQuaternionEstimationReady = true;

inline const char * attitude_representation_to_string(AttitudeRepresentation rep)
{
  switch (rep) {
    case AttitudeRepresentation::Euler:
      return "euler";
    case AttitudeRepresentation::Quaternion:
      return "quaternion";
  }
  return "unknown";
}

inline AttitudeRepresentation parse_attitude_representation(const std::string & value)
{
  if (value == "euler") {
    return AttitudeRepresentation::Euler;
  }
  if (value == "quaternion") {
    return AttitudeRepresentation::Quaternion;
  }
  throw std::runtime_error(
    "Attitude_representation='" + value +
    "' is invalid; expected euler | quaternion");
}

/**
 * Validates configuration and enforces the incomplete-mode gate.
 * Quaternion is a recognized value but refuses estimator activation until
 * kQuaternionEstimationReady. Does not silently fall back to Euler.
 */
inline void validate_attitude_representation_configuration(const parameters & par)
{
  const AttitudeRepresentation rep =
    parse_attitude_representation(par.Attitude_representation);
  if (rep == AttitudeRepresentation::Quaternion && !kQuaternionEstimationReady) {
    throw std::runtime_error(
      "Attitude_representation='quaternion' is recognized but quaternion "
      "estimation is not yet operational (LSLAM-QUAT-A2 readiness gate). "
      "Required: quaternion prediction, attitude update, and visual/init "
      "paths. Use Attitude_representation='euler' until those slices land.");
  }
}

inline AttitudeRepresentation attitude_representation_of(const parameters & par)
{
  return parse_attitude_representation(par.Attitude_representation);
}

/** Session lock: representation is fixed once estimation is active. */
class AttitudeRepresentationSession
{
public:
  void lock(AttitudeRepresentation rep)
  {
    if (locked_ && rep != representation_) {
      throw std::runtime_error(
        "Attitude_representation cannot change during an active estimation "
        "session (locked=" +
        std::string(attitude_representation_to_string(representation_)) +
        ", requested=" + attitude_representation_to_string(rep) + ")");
    }
    representation_ = rep;
    locked_ = true;
  }

  bool locked() const { return locked_; }

  AttitudeRepresentation representation() const { return representation_; }

  void require(AttitudeRepresentation expected) const
  {
    if (!locked_) {
      throw std::runtime_error(
        "Attitude representation session is not locked.");
    }
    if (representation_ != expected) {
      throw std::runtime_error(
        "Attitude representation mismatch: session=" +
        std::string(attitude_representation_to_string(representation_)) +
        ", expected=" + attitude_representation_to_string(expected));
    }
  }

private:
  AttitudeRepresentation representation_{AttitudeRepresentation::Quaternion};
  bool locked_{false};
};

// --- Minimal state accessors (mutable views; no allocation / no copy) ---

inline arma::subview_col<double> euler_attitude(arma::vec & x)
{
  return x.subvec(state_idx::kEulerRoll, state_idx::kEulerYaw);
}

inline arma::subview_col<double> quaternion_attitude(arma::vec & x)
{
  return x.subvec(state_idx::kQuatW, state_idx::kQuatZ);
}

inline arma::subview_col<double> body_angular_velocity(arma::vec & x)
{
  return x.subvec(state_idx::kOmegaX, state_idx::kOmegaZ);
}

inline arma::subview_col<double> navigation_position(arma::vec & x)
{
  return x.subvec(state_idx::kPosX, state_idx::kPosZ);
}

inline arma::subview_col<double> body_linear_velocity(arma::vec & x)
{
  return x.subvec(state_idx::kVelX, state_idx::kVelZ);
}

}  // namespace localslam

#endif  // LOCALSLAM_ATTITUDE_REPRESENTATION_HPP
