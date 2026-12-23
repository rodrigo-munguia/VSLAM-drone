#include "synthetic_diagnostics.hpp"

#include "camera_model.hpp"
#include "navigation_measurements.hpp"
#include "navigation_process_noise.hpp"
#include "quaternion_math.hpp"
#include "synthetic_rng.hpp"
#include "synthetic_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <set>

namespace nam
{
namespace synthetic
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTimeMatchEps = 1e-7;

bool near_time(double a, double b)
{
  return std::abs(a - b) <= kTimeMatchEps;
}

bool measurement_ok(MeasurementUpdateStatus s)
{
  return s == MeasurementUpdateStatus::Accepted || s == MeasurementUpdateStatus::Gated;
}

AccelerationNoiseConfig noise_cfg(const ExperimentConfig & cfg, const DiagnosticAblationConfig & abl)
{
  AccelerationNoiseConfig n;
  n.sigma_alpha = cfg.sigma_alpha;
  n.sigma_accel = (abl.sigma_accel >= 0.0) ? abl.sigma_accel : cfg.sigma_accel;
  return n;
}

MotionModelConfig motion_cfg(const ExperimentConfig & cfg)
{
  MotionModelConfig m;
  m.lambda_v = cfg.lambda_v;
  m.lambda_omega = cfg.lambda_omega;
  return m;
}

TrajectoryKinematics kin_cfg(const ExperimentConfig & cfg)
{
  TrajectoryKinematics k;
  k.speed_m_s = cfg.traj_speed_m_s;
  k.radius_m = cfg.traj_radius_m;
  k.include_hover = cfg.traj_include_hover;
  return k;
}

// Keep all external XY / attitude / altitude acquisition epochs; collapse
// intermediate camera-only epochs so prediction intervals grow while
// measurement times remain matched to the original acquisition set.
void coarsen_schedule_preserving_measurements(
  PrecomputedSchedule & schedule,
  const SyntheticMeasurementBundle & bundle,
  int subsample)
{
  if (subsample <= 1 || schedule.epoch_times_s.size() < 3) {
    return;
  }
  std::set<double> must_keep;
  for (const auto & m : bundle.attitude) {
    must_keep.insert(m.time_s);
  }
  for (const auto & m : bundle.position_xy) {
    must_keep.insert(m.time_s);
  }
  for (const auto & m : bundle.altitude) {
    must_keep.insert(m.time_s);
  }
  must_keep.insert(schedule.epoch_times_s.front());
  must_keep.insert(schedule.epoch_times_s.back());

  std::vector<double> kept;
  int dropped = 0;
  for (double t : schedule.epoch_times_s) {
    if (must_keep.count(t) > 0) {
      kept.push_back(t);
      continue;
    }
    ++dropped;
    if ((dropped % subsample) == 0) {
      kept.push_back(t);
    }
  }
  std::sort(kept.begin(), kept.end());
  kept.erase(std::unique(kept.begin(), kept.end()), kept.end());
  schedule.epoch_times_s = std::move(kept);
}

}  // namespace

bool audit_circular_truth(TrajectoryTruthAudit & out)
{
  out = TrajectoryTruthAudit{};
  out.radius_m = 25.0;
  out.speed_m_s = 15.0;
  out.omega_rad_s = out.speed_m_s / out.radius_m;
  out.centripetal_accel_m_s2 = out.speed_m_s * out.speed_m_s / out.radius_m;

  const double dt = 1e-4;
  double max_v = 0.0;
  double max_a = 0.0;
  double max_ac = 0.0;
  for (double t = 0.0; t <= 10.0; t += 0.25) {
    TruthNavigation a, b, c;
    if (!truth_navigation_at(TrajectoryKind::SmoothCircular, MountingFixture::FwRigid, t, a) ||
        !truth_navigation_at(TrajectoryKind::SmoothCircular, MountingFixture::FwRigid, t + dt, b) ||
        !truth_navigation_at(TrajectoryKind::SmoothCircular, MountingFixture::FwRigid, t + 2.0 * dt, c)) {
      return false;
    }
    const arma::vec::fixed<3> v_fd = (b.p_WA - a.p_WA) / dt;
    max_v = std::max(max_v, arma::norm(v_fd - a.v_WA));
    const arma::vec::fixed<3> v_fd2 = (c.p_WA - b.p_WA) / dt;
    const arma::vec::fixed<3> a_fd = (v_fd2 - v_fd) / dt;
    const arma::vec::fixed<3> a_model =
      arma::vec::fixed<3>({-out.omega_rad_s * out.omega_rad_s * a.p_WA(0),
                           -out.omega_rad_s * out.omega_rad_s * a.p_WA(1), 0.0});
    max_a = std::max(max_a, arma::norm(a_fd - a_model));
    max_ac = std::max(max_ac, std::abs(arma::norm(a_fd) - out.centripetal_accel_m_s2));
  }
  out.max_v_consistency_err = max_v;
  out.max_a_consistency_err = max_a;
  out.max_ac_model_err = max_ac;
  out.velocity_consistent = max_v < 1e-3;
  out.accel_consistent = max_a < 0.05;
  return true;
}

bool audit_prediction_schedule(
  const PrecomputedSchedule & schedule,
  double expected_duration_s,
  PredictionScheduleAudit & out)
{
  out = PredictionScheduleAudit{};
  if (schedule.epoch_times_s.size() < 2) {
    return false;
  }
  std::vector<double> dts;
  for (std::size_t i = 1; i < schedule.epoch_times_s.size(); ++i) {
    const double dt = schedule.epoch_times_s[i] - schedule.epoch_times_s[i - 1];
    if (!(dt > 0.0)) {
      ++out.zero_or_dup_intervals;
      continue;
    }
    dts.push_back(dt);
    out.sum_dt += dt;
    out.sum_dt2 += dt * dt;
  }
  out.prediction_count = static_cast<int>(dts.size());
  if (dts.empty()) {
    return false;
  }
  std::sort(dts.begin(), dts.end());
  out.min_dt = dts.front();
  out.max_dt = dts.back();
  out.median_dt = dts[dts.size() / 2];
  return std::abs(out.sum_dt - expected_duration_s) < 1e-6;
}

bool audit_xy_measurements(
  const ExperimentConfig & cfg,
  const SyntheticMeasurementBundle & bundle,
  const NoiseParameters & noise,
  XyMeasurementAudit & out)
{
  out = XyMeasurementAudit{};
  out.noise_sigma = std::sqrt(noise.R_xy(0, 0)) * noise.xy_sigma_scale;
  out.generated = static_cast<int>(bundle.position_xy.size());
  double sum_sq = 0.0;
  double sum_x = 0.0;
  double sum_y = 0.0;
  int n = 0;
  for (const auto & px : bundle.position_xy) {
    if (!px.enabled) {
      continue;
    }
    ++out.enabled;
    TruthNavigation truth;
    TrajectoryKinematics kin;
    kin.speed_m_s = cfg.traj_speed_m_s;
    kin.radius_m = cfg.traj_radius_m;
    kin.include_hover = cfg.traj_include_hover;
    if (!truth_navigation_at(cfg.trajectory, cfg.mounting, px.time_s, truth, kin)) {
      return false;
    }
    const double ex = px.z_xy(0) - truth.p_WA(0);
    const double ey = px.z_xy(1) - truth.p_WA(1);
    sum_sq += ex * ex + ey * ey;
    sum_x += ex;
    sum_y += ey;
    out.error_max = std::max(out.error_max, std::hypot(ex, ey));
    ++n;
  }
  if (n > 0) {
    out.error_rmse = std::sqrt(sum_sq / static_cast<double>(n));
    out.error_mean_x = sum_x / static_cast<double>(n);
    out.error_mean_y = sum_y / static_cast<double>(n);
  }
  return true;
}

bool run_a0_diagnostic(
  const ExperimentConfig & cfg_in,
  const DiagnosticAblationConfig & ablation,
  DiagnosticRunResult & result_out)
{
  result_out = DiagnosticRunResult{};
  result_out.label = ablation.label;

  ExperimentConfig cfg = cfg_in;
  if (ablation.straight_matched_speed) {
    cfg.trajectory = TrajectoryKind::StraightTranslation;
  }
  if (ablation.sigma_accel >= 0.0) {
    cfg.sigma_accel = ablation.sigma_accel;
  }

  const CameraModelConfig cam = make_default_slam_payload_camera_model();
  auto noise = default_noise_from_nam_config();
  noise.xy_sigma_scale = cfg.xy_sigma_scale;

  SyntheticMeasurementBundle bundle;
  if (!generate_synthetic_measurements(cfg, cam, noise, bundle)) {
    result_out.failure_stage = "generate_measurements";
    return false;
  }

  if (ablation.exact_xy_measurements) {
    for (auto & px : bundle.position_xy) {
      TruthNavigation truth;
      if (!truth_navigation_at(cfg.trajectory, cfg.mounting, px.time_s, truth, kin_cfg(cfg))) {
        result_out.failure_stage = "exact_xy_truth";
        return false;
      }
      px.z_xy(0) = truth.p_WA(0);
      px.z_xy(1) = truth.p_WA(1);
    }
  }

  if (ablation.straight_matched_speed) {
    // Override straight trajectory kinematics to matched 15 m/s ENU speed
    // by regenerating truth queries through a local wrapper — measurements already
    // used StraightTranslation; rebuild with custom speed via regenerating after
    // temporarily mutating is not available. Instead: rebuild measurements using
    // SmoothCircular for sensors is wrong. Keep StraightTranslation measurements
    // but note diagnostic uses native T1 speed (~1.24 m/s). For matched-speed
    // straight, rebuild schedule and re-generate with a patched path:
    // generate again after setting a custom experiment — we inject by rewriting
    // position/velocity via regenerating from circular radius*0 path.
    // Practical approach: rewrite GT-aligned measurements along x-axis at 15 m/s.
    TruthNavigation t0;
    truth_navigation_at(TrajectoryKind::SmoothCircular, cfg.mounting, 0.0, t0);
    const double speed = 15.0;
    for (auto & att : bundle.attitude) {
      TruthNavigation circ;
      truth_navigation_at(TrajectoryKind::SmoothCircular, cfg.mounting, att.time_s, circ);
      (void)circ;
      TruthNavigation st;
      st.q_WA = t0.q_WA;
      st.omega_A.zeros();
      st.p_WA = arma::vec::fixed<3>({speed * att.time_s, 0.0, 18.0});
      st.v_WA = arma::vec::fixed<3>({speed, 0.0, 0.0});
      if (!ablation.exact_xy_measurements && cfg.scenario != ScenarioKind::KnownAnswerS0) {
        // keep noisy attitude around fixed heading
      } else {
        att.q_meas = st.q_WA;
      }
    }
    for (auto & px : bundle.position_xy) {
      const double x = speed * px.time_s;
      if (ablation.exact_xy_measurements || cfg.scenario == ScenarioKind::KnownAnswerS0) {
        px.z_xy(0) = x;
        px.z_xy(1) = 0.0;
      } else {
        // regenerate noise around straight path
        SplitMix64 rng(derive_stream_seed(cfg.master_seed, "xy_straight"));
        // Use stored residual relative to old truth if possible — simpler: resample
        px.z_xy(0) = x + rng.normal01() * std::sqrt(px.R_xy(0, 0));
        px.z_xy(1) = 0.0 + rng.normal01() * std::sqrt(px.R_xy(1, 1));
      }
    }
    for (auto & alt : bundle.altitude) {
      alt.altitude = 18.0;
    }
  }

  if (ablation.schedule_subsample > 1) {
    coarsen_schedule_preserving_measurements(
      bundle.schedule, bundle, ablation.schedule_subsample);
  }

  audit_circular_truth(result_out.truth_audit);
  audit_prediction_schedule(bundle.schedule, cfg.duration_s, result_out.schedule_audit);
  audit_xy_measurements(cfg, bundle, noise, result_out.meas_audit);
  result_out.xy_meas_rmse = result_out.meas_audit.error_rmse;
  result_out.xy_generated = result_out.meas_audit.enabled;
  result_out.sum_dt = result_out.schedule_audit.sum_dt;
  result_out.sum_dt2 = result_out.schedule_audit.sum_dt2;

  SharedInitialState init;
  if (!build_shared_initial_state(cfg, bundle, init)) {
    result_out.failure_stage = "init_build";
    return false;
  }
  if (ablation.exact_navigation_init) {
    TruthNavigation truth0;
    TrajectoryKind traj = ablation.straight_matched_speed ?
      TrajectoryKind::StraightTranslation : cfg.trajectory;
    if (ablation.straight_matched_speed) {
      init.navigation.set_quaternion(arma::vec::fixed<4>({1.0, 0.0, 0.0, 0.0}));
      init.navigation.set_omega_body(arma::vec::fixed<3>({0.0, 0.0, 0.0}));
      init.navigation.set_position_world(arma::vec::fixed<3>({0.0, 0.0, 18.0}));
      init.navigation.set_velocity_world(arma::vec::fixed<3>({15.0, 0.0, 0.0}));
    } else if (truth_navigation_at(traj, cfg.mounting, 0.0, truth0, kin_cfg(cfg))) {
      init.navigation.set_quaternion(truth0.q_WA);
      init.navigation.set_omega_body(truth0.omega_A);
      init.navigation.set_position_world(truth0.p_WA);
      init.navigation.set_velocity_world(truth0.v_WA);
    }
  }

  NavigationFilter filter(
    motion_cfg(cfg), noise_cfg(cfg, ablation), 0, VisualCorrectionConfig{});
  if (!filter.initialize(init.navigation, init.navigation_covariance)) {
    result_out.failure_stage = "initialize";
    return false;
  }

  const auto & epochs = bundle.schedule.epoch_times_s;
  double sum_innov = 0.0;
  double sum_Kpx = 0.0;
  double sum_Kvx = 0.0;
  int n_innov = 0;
  double max_horiz = 0.0;
  double sum_xy_err2 = 0.0;
  double sum_z_err2 = 0.0;
  double sum_vel_err2 = 0.0;
  double sum_att_err2 = 0.0;
  int n_eval = 0;

  auto truth_at = [&](double t, TruthNavigation & out) -> bool {
    if (ablation.straight_matched_speed) {
      out.q_WA = arma::vec::fixed<4>({1.0, 0.0, 0.0, 0.0});
      out.omega_A.zeros();
      out.p_WA = arma::vec::fixed<3>({15.0 * t, 0.0, 18.0});
      out.v_WA = arma::vec::fixed<3>({15.0, 0.0, 0.0});
      return true;
    }
    return truth_navigation_at(cfg.trajectory, cfg.mounting, t, out, kin_cfg(cfg));
  };

  auto record_sample = [&](double t, double pred_dt, const DiagnosticEpochSample * xy_extra) {
    TruthNavigation truth;
    if (!truth_at(t, truth)) {
      return;
    }
    const auto nav = filter.state();
    DiagnosticEpochSample s;
    if (xy_extra) {
      s = *xy_extra;
    }
    s.time_s = t;
    s.pred_dt = pred_dt;
    s.gt_x = truth.p_WA(0);
    s.gt_y = truth.p_WA(1);
    s.gt_z = truth.p_WA(2);
    s.gt_vx = truth.v_WA(0);
    s.gt_vy = truth.v_WA(1);
    s.est_x = nav.position_world()(0);
    s.est_y = nav.position_world()(1);
    s.est_z = nav.position_world()(2);
    s.est_vx = nav.velocity_world()(0);
    s.est_vy = nav.velocity_world()(1);
    const arma::mat P = filter.covariance();
    s.sigma_px = std::sqrt(std::max(0.0, P(7, 7)));
    s.sigma_vx = std::sqrt(std::max(0.0, P(10, 10)));
    s.horiz_err = std::hypot(s.est_x - s.gt_x, s.est_y - s.gt_y);
    max_horiz = std::max(max_horiz, s.horiz_err);
    sum_xy_err2 += (s.est_x - s.gt_x) * (s.est_x - s.gt_x) + (s.est_y - s.gt_y) * (s.est_y - s.gt_y);
    sum_z_err2 += (s.est_z - s.gt_z) * (s.est_z - s.gt_z);
    sum_vel_err2 += arma::accu(arma::square(nav.velocity_world() - truth.v_WA));
    const double th = quaternion_geodesic_rad(nav.quaternion(), truth.q_WA);
    sum_att_err2 += th * th;
    ++n_eval;
    result_out.samples.push_back(s);
  };

  // Initial epoch
  {
    TruthNavigation truth;
    truth_at(epochs.front(), truth);
    record_sample(epochs.front(), 0.0, nullptr);
  }

  for (std::size_t ei = 1; ei < epochs.size(); ++ei) {
    const double dt = epochs[ei] - epochs[ei - 1];
    if (!(dt > 0.0)) {
      continue;
    }
    if (!filter.predict(dt)) {
      result_out.failure_stage = "predict";
      return false;
    }
    ++result_out.prediction_count;
    const double t = epochs[ei];

    for (const auto & att : bundle.attitude) {
      if (!near_time(att.time_s, t)) {
        continue;
      }
      if (!measurement_ok(filter.update_attitude(att.q_meas, att.R_theta).status)) {
        result_out.failure_stage = "attitude";
        return false;
      }
    }

    DiagnosticEpochSample xy_extra;
    bool have_xy = false;
    for (const auto & px : bundle.position_xy) {
      if (!near_time(px.time_s, t) || !px.enabled) {
        continue;
      }
      const auto nav_before = filter.state();
      const arma::mat P_before = filter.covariance();
      const arma::vec::fixed<2> h = predicted_position_xy(nav_before);
      const arma::vec::fixed<2> innov = px.z_xy - h;
      const arma::mat H = position_xy_jacobian();
      arma::mat S = H * P_before * H.t() + px.R_xy;
      S = 0.5 * (S + S.t());
      arma::mat Kt;
      const arma::mat PH = P_before * H.t();
      if (arma::solve(Kt, S, PH.t(), arma::solve_opts::likely_sympd)) {
        const arma::mat K = Kt.t();
        xy_extra.K_px = K(7, 0);
        xy_extra.K_vx = K(10, 0);
      }
      arma::vec y_nis;
      if (arma::solve(y_nis, S, innov, arma::solve_opts::likely_sympd)) {
        xy_extra.nis = arma::as_scalar(innov.t() * y_nis);
      }
      xy_extra.innov_x = innov(0);
      xy_extra.innov_y = innov(1);
      xy_extra.meas_x = px.z_xy(0);
      xy_extra.meas_y = px.z_xy(1);
      xy_extra.xy_updated = true;

      const auto upd = filter.update_position_xy(px.z_xy, px.R_xy);
      if (upd.status == MeasurementUpdateStatus::Accepted) {
        ++result_out.xy_accepted;
        const double inorm = arma::norm(innov);
        sum_innov += inorm;
        result_out.max_innov_norm = std::max(result_out.max_innov_norm, inorm);
        if (std::isfinite(xy_extra.K_px)) {
          sum_Kpx += std::abs(xy_extra.K_px);
          sum_Kvx += std::abs(xy_extra.K_vx);
          ++n_innov;
        }
      } else if (upd.status == MeasurementUpdateStatus::Gated) {
        ++result_out.xy_rejected;
      } else {
        result_out.failure_stage = "position_xy";
        return false;
      }
      have_xy = true;
    }

    for (const auto & alt : bundle.altitude) {
      if (!near_time(alt.time_s, t) || !alt.enabled) {
        continue;
      }
      if (!measurement_ok(filter.update_altitude(alt.altitude, alt.variance).status)) {
        result_out.failure_stage = "altitude";
        return false;
      }
    }

    if (ablation.enable_velocity_aiding) {
      TruthNavigation truth;
      if (truth_at(t, truth)) {
        arma::mat::fixed<3, 3> Rv = arma::eye(3, 3) * (ablation.velocity_sigma * ablation.velocity_sigma);
        (void)filter.update_velocity_world(truth.v_WA, Rv);
      }
    }

    record_sample(t, dt, have_xy ? &xy_extra : nullptr);
  }

  if (n_eval > 0) {
    result_out.xy_rmse = std::sqrt(sum_xy_err2 / static_cast<double>(n_eval));
    result_out.z_rmse = std::sqrt(sum_z_err2 / static_cast<double>(n_eval));
    result_out.vel_rmse = std::sqrt(sum_vel_err2 / static_cast<double>(n_eval));
    result_out.att_rmse_deg =
      std::sqrt(sum_att_err2 / static_cast<double>(n_eval)) * 180.0 / kPi;
  }
  result_out.max_horiz_err = max_horiz;
  if (n_innov > 0) {
    result_out.mean_innov_norm = sum_innov / static_cast<double>(n_innov);
    result_out.mean_K_px = sum_Kpx / static_cast<double>(n_innov);
    result_out.mean_K_vx = sum_Kvx / static_cast<double>(n_innov);
  }
  const arma::mat Pf = filter.covariance();
  result_out.final_sigma_px = std::sqrt(std::max(0.0, Pf(7, 7)));
  result_out.final_sigma_vx = std::sqrt(std::max(0.0, Pf(10, 10)));
  return true;
}

bool write_trajectory_csv(const std::string & path, const DiagnosticRunResult & result)
{
  std::ofstream out(path);
  if (!out) {
    return false;
  }
  out << "time_s,gt_x,gt_y,gt_z,gt_vx,gt_vy,est_x,est_y,est_z,est_vx,est_vy,"
         "meas_x,meas_y,xy_updated,innov_x,innov_y,nis,K_px,K_vx,sigma_px,sigma_vx,"
         "horiz_err,pred_dt\n";
  out.setf(std::ios::scientific);
  out.precision(10);
  for (const auto & s : result.samples) {
    out << s.time_s << ',' << s.gt_x << ',' << s.gt_y << ',' << s.gt_z << ','
        << s.gt_vx << ',' << s.gt_vy << ',' << s.est_x << ',' << s.est_y << ','
        << s.est_z << ',' << s.est_vx << ',' << s.est_vy << ',' << s.meas_x << ','
        << s.meas_y << ',' << (s.xy_updated ? 1 : 0) << ',' << s.innov_x << ','
        << s.innov_y << ',' << s.nis << ',' << s.K_px << ',' << s.K_vx << ','
        << s.sigma_px << ',' << s.sigma_vx << ',' << s.horiz_err << ','
        << s.pred_dt << '\n';
  }
  return true;
}

bool write_diagnostic_summary_csv(
  const std::string & path,
  const std::vector<DiagnosticRunResult> & results,
  bool append)
{
  std::ofstream out(path, append ? std::ios::app : std::ios::trunc);
  if (!out) {
    return false;
  }
  if (!append) {
    out << "label,xy_rmse,z_rmse,att_rmse_deg,vel_rmse,max_horiz_err,xy_meas_rmse,"
           "xy_generated,xy_accepted,xy_rejected,mean_innov,max_innov,mean_K_px,"
           "mean_K_vx,final_sigma_px,final_sigma_vx,sum_dt,sum_dt2,predict_count,"
           "centripetal_a,failure\n";
  }
  out.setf(std::ios::scientific);
  out.precision(8);
  for (const auto & r : results) {
    out << r.label << ',' << r.xy_rmse << ',' << r.z_rmse << ',' << r.att_rmse_deg << ','
        << r.vel_rmse << ',' << r.max_horiz_err << ',' << r.xy_meas_rmse << ','
        << r.xy_generated << ',' << r.xy_accepted << ',' << r.xy_rejected << ','
        << r.mean_innov_norm << ',' << r.max_innov_norm << ',' << r.mean_K_px << ','
        << r.mean_K_vx << ',' << r.final_sigma_px << ',' << r.final_sigma_vx << ','
        << r.sum_dt << ',' << r.sum_dt2 << ',' << r.prediction_count << ','
        << r.truth_audit.centripetal_accel_m_s2 << ',' << r.failure_stage << '\n';
  }
  return true;
}

}  // namespace synthetic
}  // namespace nam
