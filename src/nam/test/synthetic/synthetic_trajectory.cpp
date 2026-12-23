#include "synthetic_trajectory.hpp"

#include "quaternion_math.hpp"

#include <cmath>

namespace nam
{
namespace synthetic
{
namespace
{

constexpr double kPi = 3.14159265358979323846;

arma::vec::fixed<4> q_from_yaw_pitch_roll(double yaw, double pitch, double roll)
{
  arma::vec::fixed<3> phiz, phiy, phix;
  phiz.zeros();
  phiy.zeros();
  phix.zeros();
  phiz(2) = yaw;
  phiy(1) = pitch;
  phix(0) = roll;
  arma::vec::fixed<4> qz, qy, qx, q;
  quat_exp_map(phiz, qz);
  quat_exp_map(phiy, qy);
  quat_exp_map(phix, qx);
  q = quat_multiply(qz, quat_multiply(qy, qx));
  arma::vec::fixed<4> qn;
  quat_normalize(q, qn);
  return qn;
}

void apply_stabilized_residual(
  MountingFixture mounting,
  double t_s,
  double & roll,
  double & pitch)
{
  if (mounting != MountingFixture::McStabilized &&
      mounting != MountingFixture::FwStabilized) {
    return;
  }
  const double travel_lim = 35.0 * kPi / 180.0;
  const double omega = 0.35 * std::sin(0.4 * t_s);
  double residual_roll = travel_lim * std::tanh(omega * 0.2);
  double residual_pitch = 0.6 * travel_lim * std::tanh(std::sin(0.25 * t_s));
  residual_roll = std::max(-travel_lim, std::min(travel_lim, residual_roll));
  residual_pitch = std::max(-travel_lim, std::min(travel_lim, residual_pitch));
  roll += residual_roll;
  pitch += residual_pitch;
}

}  // namespace

const char * to_string(TrajectoryKind k)
{
  switch (k) {
    case TrajectoryKind::StraightTranslation: return "T1_straight";
    case TrajectoryKind::RoundedRectangle: return "T2_rounded_rect";
    case TrajectoryKind::SmoothCircular: return "T3_circular";
    default: return "unknown_traj";
  }
}

const char * to_string(MountingFixture m)
{
  switch (m) {
    case MountingFixture::McRigid: return "MC-R";
    case MountingFixture::McStabilized: return "MC-S";
    case MountingFixture::FwRigid: return "FW-R";
    case MountingFixture::FwStabilized: return "FW-S";
    default: return "unknown_mount";
  }
}

const char * to_string(ScenarioKind s)
{
  switch (s) {
    case ScenarioKind::KnownAnswerS0: return "S0";
    case ScenarioKind::NominalNoisyS1: return "S1";
    case ScenarioKind::DegradedXyS2: return "S2";
    case ScenarioKind::XyOutageS3: return "S3";
    case ScenarioKind::DynamicLandmarksS4: return "S4";
    default: return "unknown_scenario";
  }
}

const char * to_string(EstimatorRole r)
{
  switch (r) {
    case EstimatorRole::NavOnlyStrict: return "A0";
    case EstimatorRole::AugmentedNoVisual: return "A";
    case EstimatorRole::MappingOnly: return "B";
    case EstimatorRole::FullStateVisual: return "C";
    default: return "unknown_role";
  }
}

bool truth_navigation_at(
  TrajectoryKind kind,
  MountingFixture mounting,
  double t_s,
  TruthNavigation & out,
  const TrajectoryKinematics & kin)
{
  if (!std::isfinite(t_s)) {
    return false;
  }
  double yaw = 0.0;
  double pitch = 0.0;
  double roll = 0.0;
  arma::vec::fixed<3> p{};
  arma::vec::fixed<3> v{};

  switch (kind) {
    case TrajectoryKind::StraightTranslation: {
      const double speed = (kin.speed_m_s > 0.0) ? kin.speed_m_s : std::hypot(1.2, 0.3);
      const double heading = 0.35;
      yaw = heading;
      pitch = -0.08;
      roll = 0.05;
      v = arma::vec::fixed<3>({speed * std::cos(heading), speed * std::sin(heading), 0.0});
      double t_eff = t_s;
      if (kin.include_hover) {
        // Accel 0–2 s, cruise 2–6 s, decelerate 6–8 s, hover after 8 s.
        if (t_s < 2.0) {
          const double s = 0.5 * (speed / 2.0) * t_s * t_s;
          p = arma::vec::fixed<3>({s * std::cos(heading), s * std::sin(heading), 15.0});
          v *= (t_s / 2.0);
        } else if (t_s < 6.0) {
          const double s0 = 0.5 * speed * 2.0;
          p = arma::vec::fixed<3>({(s0 + speed * (t_s - 2.0)) * std::cos(heading),
                                   (s0 + speed * (t_s - 2.0)) * std::sin(heading), 15.0});
        } else if (t_s < 8.0) {
          const double s0 = 0.5 * speed * 2.0 + speed * 4.0;
          const double tau = t_s - 6.0;
          const double s = s0 + speed * tau - 0.5 * (speed / 2.0) * tau * tau;
          p = arma::vec::fixed<3>({s * std::cos(heading), s * std::sin(heading), 15.0});
          v *= (1.0 - tau / 2.0);
        } else {
          const double s_end = 0.5 * speed * 2.0 + speed * 4.0 + 0.5 * speed * 2.0;
          p = arma::vec::fixed<3>({s_end * std::cos(heading), s_end * std::sin(heading), 15.0});
          v.zeros();
        }
      } else {
        p = arma::vec::fixed<3>({0.0, 0.0, 15.0}) + v * t_eff;
      }
      out.omega_A = arma::vec::fixed<3>({0.0, 0.0, 0.0});
      break;
    }
    case TrajectoryKind::RoundedRectangle: {
      const double v_lin = (kin.speed_m_s > 0.0) ? kin.speed_m_s : 2.0;
      const double period = 20.0;
      const double phase = 2.0 * kPi * t_s / period;
      const double amp = (kin.radius_m > 0.0) ? kin.radius_m : 8.0;
      yaw = phase;
      pitch = 0.06 * std::sin(phase);
      roll = 0.12 * std::cos(phase);
      out.omega_A = arma::vec::fixed<3>({0.0, 0.06 * 2.0 * kPi / period * std::cos(phase),
                                         2.0 * kPi / period});
      v = arma::vec::fixed<3>({v_lin * std::cos(yaw), v_lin * std::sin(yaw), 0.0});
      p = arma::vec::fixed<3>({amp * std::sin(phase), amp * (1.0 - std::cos(phase)), 12.0});
      break;
    }
    case TrajectoryKind::SmoothCircular: {
      const double R = (kin.radius_m > 0.0) ? kin.radius_m : 25.0;
      const double speed = (kin.speed_m_s > 0.0) ? kin.speed_m_s : 15.0;
      const double omega = speed / R;
      yaw = omega * t_s + 0.1;
      pitch = 0.05;
      roll = 0.18;
      out.omega_A = arma::vec::fixed<3>({0.0, 0.0, omega});
      p = arma::vec::fixed<3>({R * std::cos(omega * t_s), R * std::sin(omega * t_s), 18.0});
      v = arma::vec::fixed<3>({-speed * std::sin(omega * t_s), speed * std::cos(omega * t_s), 0.0});
      break;
    }
    default:
      return false;
  }

  apply_stabilized_residual(mounting, t_s, roll, pitch);
  out.q_WA = q_from_yaw_pitch_roll(yaw, pitch, roll);
  out.p_WA = p;
  out.v_WA = v;
  return is_finite_vec(out.q_WA) && is_finite_vec(out.p_WA) && is_finite_vec(out.v_WA);
}

bool verify_trajectory_omega_consistency(
  TrajectoryKind kind,
  MountingFixture mounting,
  double t_s,
  double dt_s,
  double max_omega_err_rad_s)
{
  TruthNavigation a, b;
  if (!truth_navigation_at(kind, mounting, t_s, a) ||
      !truth_navigation_at(kind, mounting, t_s + dt_s, b)) {
    return false;
  }
  arma::vec::fixed<4> q_rel =
    quat_multiply(quat_conjugate(a.q_WA), b.q_WA);
  arma::vec::fixed<3> dth;
  if (!quat_log_map(q_rel, dth)) {
    return false;
  }
  const arma::vec::fixed<3> omega_fd = dth / dt_s;
  return arma::norm(omega_fd - a.omega_A) <= max_omega_err_rad_s;
}

}  // namespace synthetic
}  // namespace nam
