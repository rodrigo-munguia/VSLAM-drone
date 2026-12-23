#include "synthetic_experiment.hpp"

#include "covariance_math.hpp"
#include "landmark_augmentation.hpp"
#include "nam_types.hpp"
#include "quaternion_math.hpp"
#include "synthetic_metrics.hpp"
#include "synthetic_rng.hpp"
#include "synthetic_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace nam
{
namespace synthetic
{
namespace
{

constexpr double kTimeMatchEps = 1e-7;

bool near_time(double a, double b)
{
  return std::abs(a - b) <= kTimeMatchEps;
}

bool measurement_update_applied(MeasurementUpdateStatus status)
{
  return status == MeasurementUpdateStatus::Accepted ||
         status == MeasurementUpdateStatus::Gated;
}

AccelerationNoiseConfig noise_config_from_experiment(const ExperimentConfig & cfg)
{
  AccelerationNoiseConfig n;
  n.sigma_alpha = cfg.sigma_alpha;
  n.sigma_accel = cfg.sigma_accel;
  return n;
}

MotionModelConfig motion_config_from_experiment(const ExperimentConfig & cfg)
{
  MotionModelConfig m;
  m.lambda_v = cfg.lambda_v;
  m.lambda_omega = cfg.lambda_omega;
  return m;
}

TrajectoryKinematics kinematics_from_experiment(const ExperimentConfig & cfg)
{
  TrajectoryKinematics k;
  k.speed_m_s = cfg.traj_speed_m_s;
  k.radius_m = cfg.traj_radius_m;
  k.include_hover = cfg.traj_include_hover;
  return k;
}

VisualCorrectionConfig visual_config_for_role(EstimatorRole role, bool gating)
{
  VisualCorrectionConfig vc;
  vc.Visual_update_mode = (role == EstimatorRole::FullStateVisual) ? 1 : 0;
  vc.Sigma_cam_uv = 2.0;
  vc.gating.enabled = gating;
  return vc;
}

arma::mat make_initial_navigation_covariance()
{
  arma::mat P = arma::eye(kNavStateDim, kNavStateDim);
  const double sq_att = 0.05 * 0.05;
  const double sq_omg = 0.5 * 0.5;
  const double sq_pos = 1.0 * 1.0;
  const double sq_vel = 2.0 * 2.0;
  P.submat(0, 0, 3, 3) *= sq_att;
  P.submat(4, 4, 6, 6) *= sq_omg;
  P.submat(7, 7, 9, 9) *= sq_pos;
  P.submat(10, 10, 12, 12) *= sq_vel;
  return P;
}

}  // namespace

NoiseParameters default_noise_from_nam_config()
{
  NoiseParameters n;
  const double sa = 0.05;
  n.R_theta = arma::eye(3, 3) * (sa * sa);
  n.R_xy = arma::eye(2, 2);
  n.R_xy(0, 0) = 1.0;
  n.R_xy(1, 1) = 1.0;
  n.R_alt = 1.5 * 1.5;
  n.R_uv = arma::eye(2, 2) * (2.0 * 2.0);
  return n;
}

bool build_shared_initial_state(
  const ExperimentConfig & cfg,
  const SyntheticMeasurementBundle & bundle,
  SharedInitialState & init_out)
{
  init_out = SharedInitialState{};
  TruthNavigation truth0;
  if (!truth_navigation_at(
        cfg.trajectory, cfg.mounting, 0.0, truth0, kinematics_from_experiment(cfg))) {
    return false;
  }
  SplitMix64 rng(derive_stream_seed(cfg.master_seed, "init_nav"));
  NavigationState nav;
  nav.set_quaternion(truth0.q_WA);
  arma::vec::fixed<3> dth;
  dth(0) = 0.02 * rng.normal01();
  dth(1) = 0.02 * rng.normal01();
  dth(2) = 0.02 * rng.normal01();
  arma::vec::fixed<4> dq;
  if (!quat_exp_map(dth, dq)) {
    return false;
  }
  arma::vec::fixed<4> q_init = quat_multiply(truth0.q_WA, dq);
  quat_normalize(q_init, q_init);
  nav.set_quaternion(q_init);
  nav.set_omega_body(truth0.omega_A);
  nav.set_position_world(truth0.p_WA + arma::vec::fixed<3>({rng.normal01(), rng.normal01(), 0.5 * rng.normal01()}));
  nav.set_velocity_world(truth0.v_WA);
  init_out.navigation = nav;
  init_out.navigation_covariance = make_initial_navigation_covariance();

  SplitMix64 rng_lm(derive_stream_seed(cfg.master_seed, "init_lm"));
  const arma::mat R_lm = 4.0 * arma::eye(3, 3);
  for (const auto & gt : bundle.ground_truth_landmarks) {
    SharedInitialState::LandmarkPrior lp;
    lp.id = gt.id;
    lp.covariance = R_lm;
    lp.mean = gt.m_W + arma::vec::fixed<3>(
      {rng_lm.normal01() * 2.0, rng_lm.normal01() * 2.0, rng_lm.normal01() * 1.0});
    GroundTruthLandmark est;
    est.id = gt.id;
    est.m_W = lp.mean;
    init_out.landmark_initial_estimates.push_back(est);
    init_out.landmarks.push_back(lp);
  }
  return true;
}

bool run_estimator_experiment(
  EstimatorRole role,
  const ExperimentConfig & cfg,
  const SyntheticMeasurementBundle & bundle,
  const SharedInitialState & init,
  const CameraModelConfig & camera,
  RunTelemetry & telemetry_out)
{
  telemetry_out = RunTelemetry{};
  const auto fail = [&](const char * stage) {
    telemetry_out.failure_stage = stage;
    return false;
  };
  const std::size_t max_lm =
    (role == EstimatorRole::NavOnlyStrict) ? 0 : static_cast<std::size_t>(cfg.max_landmarks);
  NavigationFilter filter(
    motion_config_from_experiment(cfg),
    noise_config_from_experiment(cfg),
    max_lm,
    visual_config_for_role(role, cfg.visual_gating));
  if (!filter.initialize(init.navigation, init.navigation_covariance)) {
    return fail("initialize");
  }

  if (role != EstimatorRole::NavOnlyStrict) {
    for (const auto & lp : init.landmarks) {
      arma::mat C = arma::zeros(filter.augmented_state().n_elem, 3);
      if (cfg.landmark_init == LandmarkInitModel::NavigationDependent) {
        arma::mat J = arma::zeros(3, kNavStateDim);
        J(0, 7) = 1.0;
        J(1, 8) = 1.0;
        J(2, 9) = 1.0;
        arma::mat Rc = lp.covariance;
        if (filter.augment_landmark_from_navigation(lp.id, lp.mean, J, Rc).status !=
          LandmarkAugmentStatus::Accepted) {
          return fail("initial_augment_nav_dep");
        }
      } else {
        if (filter.augment_landmark(lp.id, lp.mean, C, lp.covariance).status !=
          LandmarkAugmentStatus::Accepted) {
          return fail("initial_augment");
        }
      }
    }
  }

  const auto & epochs = bundle.schedule.epoch_times_s;

  const auto process_epoch = [&](double t) -> bool {
    for (const auto & att : bundle.attitude) {
      if (!near_time(att.time_s, t)) {
        continue;
      }
      if (!measurement_update_applied(filter.update_attitude(att.q_meas, att.R_theta).status)) {
        return fail("attitude");
      }
    }
    for (const auto & px : bundle.position_xy) {
      if (!near_time(px.time_s, t) || !px.enabled) {
        continue;
      }
      if (!measurement_update_applied(filter.update_position_xy(px.z_xy, px.R_xy).status)) {
        return fail("position_xy");
      }
    }
    for (const auto & alt : bundle.altitude) {
      if (!near_time(alt.time_s, t) || !alt.enabled) {
        continue;
      }
      if (!measurement_update_applied(
            filter.update_altitude(alt.altitude, alt.variance).status)) {
        return fail("altitude");
      }
    }

    for (const auto & ev : bundle.landmark_events) {
      if (ev.time_s != t) {
        continue;
      }
      if (role == EstimatorRole::NavOnlyStrict) {
        continue;
      }
      if (ev.op == LandmarkManageEvent::Op::Augment) {
        auto it = std::find_if(
          init.landmarks.begin(), init.landmarks.end(),
          [&](const SharedInitialState::LandmarkPrior & p) { return p.id == ev.id; });
        if (it == init.landmarks.end()) {
          return fail("landmark_event_missing_prior");
        }
        arma::mat C = arma::zeros(filter.augmented_state().n_elem, 3);
        if (filter.augment_landmark(ev.id, it->mean, C, it->covariance).status !=
          LandmarkAugmentStatus::Accepted) {
          return fail("landmark_augment");
        }
      } else if (ev.op == LandmarkManageEvent::Op::Remove) {
        if (filter.remove_landmark(ev.id).status != LandmarkRemoveStatus::Accepted) {
          return fail("landmark_remove");
        }
      } else if (ev.op == LandmarkManageEvent::Op::RemoveBatch) {
        if (filter.remove_landmarks(ev.batch_ids).status != LandmarkRemoveStatus::Accepted) {
          return fail("landmark_remove_batch");
        }
      }
    }

    if (role == EstimatorRole::MappingOnly || role == EstimatorRole::FullStateVisual) {
      for (const auto & vm : bundle.visual) {
        if (!near_time(vm.time_s, t) || vm.held_out) {
          continue;
        }
        const auto r = filter.update_landmark_observation(
          vm.landmark_id, vm.pixel, camera, vm.R_uv, InnovationGatingConfig{});
        if (r.status == MeasurementUpdateStatus::Accepted) {
          ++telemetry_out.visual_accepted;
        } else if (r.status == MeasurementUpdateStatus::Gated ||
                   r.status == MeasurementUpdateStatus::InvalidInput ||
                   r.status == MeasurementUpdateStatus::NumericalFailure) {
          ++telemetry_out.visual_rejected;
        }
      }
    }
    return true;
  };

  if (!epochs.empty() && !process_epoch(epochs.front())) {
    if (telemetry_out.failure_stage.empty()) {
      telemetry_out.failure_stage = "epoch_initial";
    }
    return false;
  }

  for (std::size_t ei = 1; ei < epochs.size(); ++ei) {
    const double dt = epochs[ei] - epochs[ei - 1];
    if (!(dt > 0.0)) {
      continue;
    }
    if (!filter.predict(dt)) {
      return fail("predict");
    }
    ++telemetry_out.prediction_count;
    if (!process_epoch(epochs[ei])) {
      if (telemetry_out.failure_stage.empty()) {
        telemetry_out.failure_stage = "epoch";
      }
      return false;
    }
  }

  TruthNavigation truth_f;
  if (!truth_navigation_at(
        cfg.trajectory, cfg.mounting, cfg.duration_s, truth_f,
        kinematics_from_experiment(cfg))) {
    return fail("truth_final");
  }
  telemetry_out.nav_final = evaluate_navigation_accuracy(filter, truth_f);
  telemetry_out.map_final =
    evaluate_map_accuracy(filter, bundle.ground_truth_landmarks, init.landmark_initial_estimates);
  telemetry_out.cov_final = diagnose_covariance(filter.augmented_covariance());
  telemetry_out.nav_state_final = filter.augmented_state().subvec(0, kNavStateDim - 1);
  telemetry_out.nav_cov_final = filter.augmented_covariance().submat(
    0, 0, kNavStateDim - 1, kNavStateDim - 1);
  return true;
}

}  // namespace synthetic
}  // namespace nam