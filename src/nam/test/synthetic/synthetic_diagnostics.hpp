#ifndef NAM_TEST_SYNTHETIC_DIAGNOSTICS_HPP
#define NAM_TEST_SYNTHETIC_DIAGNOSTICS_HPP

// NAM-A2b.6a — navigation-only diagnostic telemetry (test harness only).

#include "synthetic_experiment.hpp"

#include <limits>
#include <string>
#include <vector>

namespace nam
{
namespace synthetic
{

struct TrajectoryTruthAudit
{
  double radius_m = 0.0;
  double speed_m_s = 0.0;
  double omega_rad_s = 0.0;
  double centripetal_accel_m_s2 = 0.0;
  double max_v_consistency_err = 0.0;
  double max_a_consistency_err = 0.0;
  double max_ac_model_err = 0.0;
  bool velocity_consistent = false;
  bool accel_consistent = false;
};

struct PredictionScheduleAudit
{
  int prediction_count = 0;
  double sum_dt = 0.0;
  double sum_dt2 = 0.0;
  double min_dt = 0.0;
  double median_dt = 0.0;
  double max_dt = 0.0;
  int zero_or_dup_intervals = 0;
};

struct XyMeasurementAudit
{
  int generated = 0;
  int enabled = 0;
  double noise_sigma = 0.0;
  double error_rmse = 0.0;
  double error_max = 0.0;
  double error_mean_x = 0.0;
  double error_mean_y = 0.0;
};

struct DiagnosticEpochSample
{
  double time_s = 0.0;
  double gt_x = 0.0;
  double gt_y = 0.0;
  double gt_z = 0.0;
  double gt_vx = 0.0;
  double gt_vy = 0.0;
  double est_x = 0.0;
  double est_y = 0.0;
  double est_z = 0.0;
  double est_vx = 0.0;
  double est_vy = 0.0;
  double meas_x = std::numeric_limits<double>::quiet_NaN();
  double meas_y = std::numeric_limits<double>::quiet_NaN();
  bool xy_updated = false;
  double innov_x = std::numeric_limits<double>::quiet_NaN();
  double innov_y = std::numeric_limits<double>::quiet_NaN();
  double nis = std::numeric_limits<double>::quiet_NaN();
  double K_px = std::numeric_limits<double>::quiet_NaN();
  double K_vx = std::numeric_limits<double>::quiet_NaN();
  double sigma_px = 0.0;
  double sigma_vx = 0.0;
  double horiz_err = 0.0;
  double pred_dt = 0.0;
};

struct DiagnosticAblationConfig
{
  std::string label = "baseline";
  bool exact_xy_measurements = false;
  bool exact_navigation_init = false;
  bool straight_matched_speed = false;
  bool enable_velocity_aiding = false;
  double sigma_accel = -1.0;  // <0 → use experiment default
  double velocity_sigma = 0.5;
  // If >0, coarsen schedule by keeping only every Nth intermediate epoch
  // between measurement epochs (diagnostic partition sensitivity).
  int schedule_subsample = 1;
};

struct DiagnosticRunResult
{
  std::string label;
  double xy_rmse = 0.0;
  double z_rmse = 0.0;
  double att_rmse_deg = 0.0;
  double vel_rmse = 0.0;
  double max_horiz_err = 0.0;
  double xy_meas_rmse = 0.0;
  int xy_generated = 0;
  int xy_accepted = 0;
  int xy_rejected = 0;
  double mean_innov_norm = 0.0;
  double max_innov_norm = 0.0;
  double mean_K_px = 0.0;
  double mean_K_vx = 0.0;
  double final_sigma_px = 0.0;
  double final_sigma_vx = 0.0;
  double sum_dt = 0.0;
  double sum_dt2 = 0.0;
  int prediction_count = 0;
  std::vector<DiagnosticEpochSample> samples;
  TrajectoryTruthAudit truth_audit;
  PredictionScheduleAudit schedule_audit;
  XyMeasurementAudit meas_audit;
  std::string failure_stage;
};

bool audit_circular_truth(TrajectoryTruthAudit & out);

bool audit_prediction_schedule(
  const PrecomputedSchedule & schedule,
  double expected_duration_s,
  PredictionScheduleAudit & out);

bool audit_xy_measurements(
  const ExperimentConfig & cfg,
  const SyntheticMeasurementBundle & bundle,
  const NoiseParameters & noise,
  XyMeasurementAudit & out);

bool run_a0_diagnostic(
  const ExperimentConfig & cfg,
  const DiagnosticAblationConfig & ablation,
  DiagnosticRunResult & result_out);

bool write_trajectory_csv(
  const std::string & path,
  const DiagnosticRunResult & result);

bool write_diagnostic_summary_csv(
  const std::string & path,
  const std::vector<DiagnosticRunResult> & results,
  bool append);

}  // namespace synthetic
}  // namespace nam

#endif
