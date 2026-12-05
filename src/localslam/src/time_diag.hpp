#pragma once
// Opt-in LocalSLAM timing diagnostics (disabled by default).
// Enable: LSLAM_TIME_DIAG=1  or  Time_diag_enable:=true
// Summary JSON: LSLAM_TIME_DIAG_SUMMARY_PATH (default /tmp/lslam_time_diag_summary.json)
// Trace: LSLAM_TIME_DIAG_TRACE=1 (ring cap 512)
// JSON object names (temporal_b1, temporal_b3e, …) are kept so archived
// TIME-B/C summaries remain interpretable; counters still describe production.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>

namespace localslam {
namespace time_diag {

constexpr size_t kTraceCap = 512;

inline bool env_truthy(const char * v)
{
  return v != nullptr &&
         (std::strcmp(v, "1") == 0 || std::strcmp(v, "true") == 0 ||
          std::strcmp(v, "yes") == 0);
}

/** Call once from component after ROS params loaded (optional OR with env). */
void configure_from_param(bool param_enable);

bool enabled();

bool trace_enabled();

const char * summary_path();

double mono_ms_now();

/** Mirrors production prediction cap/gate without mutating estimator state. */
struct PredictionObs
{
  double elapsed_wall_s{0};
  double mono_cam_frame_period_s{0.0333};
  int max_freq_output{100};
  std::string data_origin;
  double x_vel_run_time{1.0};
  std::string data_type;
  bool receiving_data{true};
  std::string prediction_model{"noise_driven"};
};

struct PredictionRecord
{
  double requested_wall_s{0};
  double after_cap_s{0};
  double applied_s{0};
  bool gate_open{false};
  bool pred_executed{false};
  bool cap_active{false};
  bool last_time_advanced{false};
};

PredictionRecord observe_prediction_step(const PredictionObs & obs);

void record_prediction_step(
  const PredictionObs & obs, const PredictionRecord & rec);

void record_measurement_received(const char * modality);
void record_measurement_buffered(
  const char * modality, long int acqu_ms, bool overwritten);
void record_buffer_depth(int depth);
void record_measurement_rejected(const char * modality, const char * reason);
void record_measurement_consumed(
  const char * modality, long int acqu_ms, long int last_att_ms,
  long int last_alt_ms, bool kf_stamp_valid, long int kf_source_ms);

void record_empty_poll();
void record_ekf_loop_step(bool initialized, const char * data_type);
void record_stage_ms(const char * stage, double duration_ms);
void record_odometry_publish();
void record_keyframe_publish(bool source_stamp_valid, long int source_ms);

void on_reset();
void on_enable_transition(bool enabled);

/** TIME-B1: last consumed acquisition ns + authoritative-state validity. */
void record_temporal_b1(
  bool state_time_authoritative,
  bool last_consumed_valid,
  int64_t last_consumed_ns);

/** TIME-B2 measurement-time path (diagnostic counters). */
void record_temporal_b2_authoritative(int64_t state_time_ns);
void record_meas_time_equal();
void record_meas_time_late(const char * modality);
void record_meas_time_invalid(const char * modality);
void record_meas_time_gap_reject(const char * modality);
/** Captures at most one first gap_too_large event when time_diag enabled. */
void record_meas_time_first_gap_failure(
  const char * modality,
  int64_t meas_acq_ns,
  long int modality_ms,
  long int data_ms,
  int64_t state_time_ns,
  double dt_s,
  double max_gap_s);
void record_meas_time_propagation(
  double requested_s,
  double integrated_s,
  int substeps,
  double max_substep_s,
  double unaccounted_s,
  bool success);
void record_meas_time_propagation_failure();
void record_meas_time_last_prop_success(
  const char * modality, int64_t meas_acq_ns);

uint64_t test_meas_accepted_count();
uint64_t test_meas_late_count();
uint64_t test_meas_invalid_count();
uint64_t test_meas_equal_count();

/** TIME-B3 ordered measurement buffer. */
void record_meas_b3_admitted(const char * modality);
void record_meas_b3_overflow_reject(const char * modality);
void record_meas_b3_attitude_selection_skip();
void record_meas_b3_invalid_timestamp(const char * modality);
void record_meas_b3_reorder_hold();
void record_meas_b3_equal_tiebreak();
void record_meas_b3_consumed(const char * modality);
void record_meas_b3_frame_consumed();
void record_meas_b3_worker_wake();
void record_meas_b3_worker_idle_wait();
void record_meas_b3_pre_enable_drop(const char * modality);
void record_meas_b3_enable_buffer_clear();

/** TIME-B3d latest-value ingress. */
void record_meas_b3d_freq_selection_skip(const char * modality);
void record_meas_b3d_logical_select(const char * modality);
void record_meas_b3d_computational_overwrite(const char * modality);
void record_meas_b3d_stale_arrival(const char * modality);
uint64_t test_meas_b3d_freq_skip_count();
uint64_t test_meas_b3d_logical_select_count();

/** TIME-B3e prediction-only (physical logical time). */
void record_meas_b3e_prediction_only_propagation(
  double requested_s,
  double integrated_s,
  int substeps,
  double max_substep_s);
void record_meas_b3e_skipped_not_due();
void record_meas_b3e_invalid_logical_clock();
void record_meas_b3e_skipped_gap_too_large();
void record_meas_b3e_prediction_only_failure();

uint64_t test_meas_b3e_prediction_only_count();
uint64_t test_meas_b3e_skipped_not_due_count();

/** TIME-B3e.2c: completed regular cycles + logical−state age (opt-in aggregate). */
void record_regular_ekf_cycle_completed();
void record_state_age_logical_vs_authoritative(
  int64_t logical_ns, int64_t authoritative_state_ns);

/** TIME-E2: horizon, retention, and association observability. */
void record_horizon_timing_snapshot(
  double estimation_delay_s,
  int64_t logical_ns,
  int64_t horizon_ns,
  int64_t authoritative_state_ns);
void record_meas_b3_overflow_drop_future(const char * modality);
void record_meas_b3_drop_unselected_eligible(const char * modality);
void record_meas_b3_cycle_selected(const char * modality, int64_t acq_ns);
void record_meas_b3_correction_dispatch(const char * modality);
void record_modality_buffer_depth(const char * modality, int depth);
void record_range_image_assoc_delta_ms(long int delta_ms, bool latch_used);
void record_range_image_stale_reuse_diag();

uint64_t test_meas_b3_overflow_future_count();
uint64_t test_meas_b3_unselected_eligible_drop_count();
uint64_t test_horizon_samples();

uint64_t test_regular_ekf_cycles_completed();
int64_t test_state_age_ns_max();

uint64_t test_meas_prop_success_count();
uint64_t test_meas_gap_reject_count();
uint64_t test_meas_b3_overflow_count();
uint64_t test_meas_b3_attitude_skip_count();

void maybe_periodic_flush();
void write_summary();
void reset_counters();

/** Test / shutdown hook. */
void set_enabled_for_test(bool on);

/** Test access to cumulative truncated time. */
double test_cum_cap_truncated_s();

bool test_state_time_authoritative();
bool test_last_consumed_valid();
int64_t test_last_consumed_ns();

}  // namespace time_diag
}  // namespace localslam