#include "synthetic_observation.hpp"

#include "quaternion_math.hpp"
#include "synthetic_rng.hpp"
#include "synthetic_trajectory.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>
#include <set>

namespace nam
{
namespace synthetic
{
namespace
{

constexpr double kCamDt = 1.0 / 31.25;
constexpr double kAttDt = 0.02;  // 50 Hz nominal accepted attitude
constexpr double kPosDt = 0.04;  // 25 Hz XY / altitude

bool time_on_grid(double t, double dt, double eps)
{
  if (dt <= 0.0) {
    return false;
  }
  const double n = std::round(t / dt);
  return std::abs(t - n * dt) <= eps;
}

}  // namespace

bool independent_project_landmark_truth(
  const TruthNavigation & nav,
  const CameraModelConfig & camera,
  const arma::vec::fixed<3> & m_W,
  arma::vec::fixed<2> & pixel_out,
  double & depth_C_out)
{
  if (!validate_camera_model(camera) || !is_finite_vec(m_W)) {
    return false;
  }
  arma::mat::fixed<3, 3> R_WA, R_AC, R_WC;
  if (!rotation_matrix_WB(nav.q_WA, R_WA)) {
    return false;
  }
  if (!camera_to_ahrs_rotation(camera.extrinsics, R_AC)) {
    return false;
  }
  R_WC = R_WA * R_AC;
  const arma::vec::fixed<3> p_WC = nav.p_WA + R_WA * camera.extrinsics.p_AC;
  const arma::vec::fixed<3> m_C = R_WC.t() * (m_W - p_WC);
  depth_C_out = m_C(2);
  if (!(depth_C_out > camera.min_depth_m)) {
    return false;
  }
  // Independent Bouguet radial (k1,k2) — duplicate of the supported equations,
  // deliberately not calling nam::project_camera_point / project_distorted_*.
  const auto & K = camera.intrinsics;
  const double x = m_C(0) / depth_C_out;
  const double y = m_C(1) / depth_C_out;
  const double k1 = K.distortion_k(0);
  const double k2 = K.distortion_k(1);
  const double r2 = x * x + y * y;
  const double d = 1.0 + k1 * r2 + k2 * r2 * r2;
  pixel_out(0) = K.fx * (x * d) + K.cx;
  pixel_out(1) = K.fy * (y * d) + K.cy;
  return std::isfinite(pixel_out(0)) && std::isfinite(pixel_out(1)) &&
         std::isfinite(d);
}

double snap_time_s(double t_s)
{
  // Integer microseconds avoid ULP duplicates across sensor grids.
  return std::round(t_s * 1.0e6) / 1.0e6;
}

bool build_synthetic_schedule(
  double duration_s,
  PrecomputedSchedule & schedule_out,
  bool include_camera_epochs)
{
  if (!(duration_s > 0.0) || !std::isfinite(duration_s)) {
    return false;
  }
  std::set<double> times;
  times.insert(0.0);
  const double dur = snap_time_s(duration_s);
  if (include_camera_epochs) {
    for (double t = 0.0; t <= dur + 1e-9; t += kCamDt) {
      times.insert(std::min(dur, snap_time_s(t)));
    }
  }
  for (double t = 0.0; t <= dur + 1e-9; t += kAttDt) {
    times.insert(std::min(dur, snap_time_s(t)));
  }
  for (double t = 0.0; t <= dur + 1e-9; t += kPosDt) {
    times.insert(std::min(dur, snap_time_s(t)));
  }
  schedule_out.epoch_times_s.assign(times.begin(), times.end());
  schedule_out.t_start_s = 0.0;
  schedule_out.t_end_s = dur;
  std::ostringstream oss;
  oss << "sched_n" << schedule_out.epoch_times_s.size() << "_dur" << std::fixed
      << std::setprecision(4) << dur;
  schedule_out.schedule_id = oss.str();
  return schedule_out.epoch_times_s.size() >= 2;
}

std::vector<GroundTruthLandmark> make_terrain_scene(int count, uint64_t seed)
{
  std::vector<GroundTruthLandmark> lm;
  SplitMix64 rng(seed);
  const int side = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(count))));
  int placed = 0;
  for (int ix = 0; ix < side && placed < count; ++ix) {
    for (int iy = 0; iy < side && placed < count; ++iy) {
      GroundTruthLandmark g;
      g.id = static_cast<LandmarkId>(1000 + placed);
      const double x = -30.0 + 60.0 * static_cast<double>(ix) / std::max(1, side - 1);
      const double y = -20.0 + 40.0 * static_cast<double>(iy) / std::max(1, side - 1);
      const double z = -0.5 + 1.5 * rng.uniform01();
      g.m_W = arma::vec::fixed<3>({x, y, z});
      lm.push_back(g);
      ++placed;
    }
  }
  return lm;
}

bool generate_synthetic_measurements(
  const ExperimentConfig & cfg,
  const CameraModelConfig & camera,
  const NoiseParameters & noise,
  SyntheticMeasurementBundle & bundle_out)
{
  bundle_out = SyntheticMeasurementBundle{};
  if (!build_synthetic_schedule(
        cfg.duration_s, bundle_out.schedule, cfg.include_camera_prediction_epochs)) {
    return false;
  }
  bundle_out.ground_truth_landmarks =
    make_terrain_scene(cfg.initial_landmark_count, derive_stream_seed(cfg.master_seed, "scene"));

  SplitMix64 rng_att(derive_stream_seed(cfg.master_seed, "att"));
  SplitMix64 rng_xy(derive_stream_seed(cfg.master_seed, "xy"));
  SplitMix64 rng_alt(derive_stream_seed(cfg.master_seed, "alt"));
  SplitMix64 rng_uv(derive_stream_seed(cfg.master_seed, "uv"));

  const double outage_start = cfg.outage_start_s;
  const double outage_end = cfg.outage_end_s;
  const bool have_outage = outage_start >= 0.0 && outage_end > outage_start;

  arma::mat::fixed<2, 2> R_xy_scaled = noise.R_xy * (noise.xy_sigma_scale * noise.xy_sigma_scale);

  for (double t : bundle_out.schedule.epoch_times_s) {
  TruthNavigation truth;
    TrajectoryKinematics kin;
    kin.speed_m_s = cfg.traj_speed_m_s;
    kin.radius_m = cfg.traj_radius_m;
    kin.include_hover = cfg.traj_include_hover;
    if (!truth_navigation_at(cfg.trajectory, cfg.mounting, t, truth, kin)) {
      return false;
    }
    if (time_on_grid(t, kAttDt, 1e-6)) {
      AttitudeMeasurement m;
      m.time_s = t;
      m.R_theta = noise.R_theta;
      arma::vec::fixed<3> dth;
      dth(0) = rng_att.normal01() * std::sqrt(m.R_theta(0, 0));
      dth(1) = rng_att.normal01() * std::sqrt(m.R_theta(1, 1));
      dth(2) = rng_att.normal01() * std::sqrt(m.R_theta(2, 2));
      arma::vec::fixed<4> dq;
      if (!quat_exp_map(dth, dq)) {
        return false;
      }
      m.q_meas = quat_multiply(truth.q_WA, dq);
      arma::vec::fixed<4> qn;
      quat_normalize(m.q_meas, qn);
      m.q_meas = qn;
      if (cfg.scenario == ScenarioKind::KnownAnswerS0) {
        m.q_meas = truth.q_WA;
      }
      bundle_out.attitude.push_back(m);
    }
    if (time_on_grid(t, kPosDt, 1e-6)) {
      PositionMeasurement px;
      px.time_s = t;
      px.R_xy = R_xy_scaled;
      px.enabled = true;
      if (have_outage && t >= outage_start && t <= outage_end) {
        px.enabled = false;
      }
      const double ns = (cfg.scenario == ScenarioKind::KnownAnswerS0) ? 0.0 : 1.0;
      px.z_xy(0) = truth.p_WA(0) + ns * rng_xy.normal01() * std::sqrt(px.R_xy(0, 0));
      px.z_xy(1) = truth.p_WA(1) + ns * rng_xy.normal01() * std::sqrt(px.R_xy(1, 1));
      bundle_out.position_xy.push_back(px);

      AltitudeMeasurement alt;
      alt.time_s = t;
      alt.variance = noise.R_alt;
      alt.enabled = true;
      alt.altitude = truth.p_WA(2) + ns * rng_alt.normal01() * std::sqrt(alt.variance);
      bundle_out.altitude.push_back(alt);
    }
    if (time_on_grid(t, kCamDt, 1e-6)) {
      int vis_idx = 0;
      for (const auto & gt : bundle_out.ground_truth_landmarks) {
        arma::vec::fixed<2> pix;
        double depth = 0.0;
        if (!independent_project_landmark_truth(truth, camera, gt.m_W, pix, depth)) {
          continue;
        }
        const auto & K = camera.intrinsics;
        const double margin = 2.0;
        if (pix(0) < margin || pix(0) > K.width - 1 - margin ||
            pix(1) < margin || pix(1) > K.height - 1 - margin) {
          continue;
        }
        // Deterministic subsample: at most 6 landmarks per frame.
        if ((vis_idx % 2) != 0) {
          ++vis_idx;
          continue;
        }
        ++vis_idx;
        VisualMeasurement vm;
        vm.time_s = t;
        vm.landmark_id = gt.id;
        vm.R_uv = noise.R_uv;
        const double ns = (cfg.scenario == ScenarioKind::KnownAnswerS0) ? 0.0 : 1.0;
        vm.pixel(0) = pix(0) + ns * rng_uv.normal01() * std::sqrt(vm.R_uv(0, 0));
        vm.pixel(1) = pix(1) + ns * rng_uv.normal01() * std::sqrt(vm.R_uv(1, 1));
        vm.held_out = (static_cast<int>(vis_idx) % 7 == 0);
        bundle_out.visual.push_back(vm);
      }
    }
  }

  auto merge_schedule_times = [&](const std::vector<double> & extra_times) {
    std::set<double> times(bundle_out.schedule.epoch_times_s.begin(),
      bundle_out.schedule.epoch_times_s.end());
    for (double t : extra_times) {
      times.insert(t);
    }
    bundle_out.schedule.epoch_times_s.assign(times.begin(), times.end());
  };

  if (cfg.scenario == ScenarioKind::DynamicLandmarksS4) {
    const double t_mid =
      std::round((0.45 * cfg.duration_s) / kCamDt) * kCamDt;
    for (std::size_t i = 0; i < bundle_out.ground_truth_landmarks.size() / 4; ++i) {
      LandmarkManageEvent rm;
      rm.time_s = t_mid;
      rm.op = LandmarkManageEvent::Op::Remove;
      rm.id = bundle_out.ground_truth_landmarks[i].id;
      bundle_out.landmark_events.push_back(rm);
    }
    LandmarkManageEvent reaug;
    reaug.time_s = std::round((t_mid + 0.5) / kCamDt) * kCamDt;
    reaug.op = LandmarkManageEvent::Op::Augment;
    if (!bundle_out.ground_truth_landmarks.empty()) {
      reaug.id = bundle_out.ground_truth_landmarks.front().id;
      reaug.initial_position = bundle_out.ground_truth_landmarks.front().m_W;
      bundle_out.landmark_events.push_back(reaug);
    }
    std::vector<double> lm_times;
    for (const auto & ev : bundle_out.landmark_events) {
      lm_times.push_back(ev.time_s);
    }
    merge_schedule_times(lm_times);
    auto snap_to_schedule = [&](double t) {
      double best = bundle_out.schedule.epoch_times_s.front();
      double best_d = std::abs(t - best);
      for (double e : bundle_out.schedule.epoch_times_s) {
        const double d = std::abs(t - e);
        if (d < best_d) {
          best = e;
          best_d = d;
        }
      }
      return best;
    };
    for (auto & ev : bundle_out.landmark_events) {
      ev.time_s = snap_to_schedule(ev.time_s);
    }
  }
  if (cfg.outage_start_s >= 0.0 && cfg.outage_end_s > cfg.outage_start_s) {
    merge_schedule_times({cfg.outage_start_s, cfg.outage_end_s});
  }
  return true;
}

}  // namespace synthetic
}  // namespace nam