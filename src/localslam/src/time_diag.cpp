#include "time_diag.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace localslam {
namespace time_diag {

namespace {

std::mutex g_mu;
bool g_param_enable{false};
bool g_force_test{false};
uint64_t g_trace_drop{0};

struct LatencyAgg {
  uint64_t n{0};
  double sum_ms{0};
  double max_ms{0};
  std::vector<double> recent;  // bounded reservoir for rough p95
};

struct ModalityAgg {
  uint64_t received{0};
  uint64_t buffered{0};
  uint64_t overwritten{0};
  uint64_t consumed{0};
  uint64_t rejected{0};
  uint64_t max_buffer_depth{0};
  LatencyAgg residence_ms;
  LatencyAgg acq_to_consume_ms;  // when acqu known
};

struct TraceEvent
{
  double mono_ms{0};
  const char * kind{""};
  const char * modality{""};
  long int acqu_ms{0};
  double wall_dt_req{0};
  double wall_dt_app{0};
};

struct PredictionStats
{
  uint64_t step_observations{0};
  uint64_t gate_open{0};
  uint64_t gate_throttled{0};
  uint64_t pred_executed{0};
  uint64_t pred_skipped_not_receiving{0};
  uint64_t pred_skipped_wrong_model{0};
  uint64_t cap_activations{0};
  double cum_requested_s{0};
  double cum_applied_s{0};
  double cum_truncated_s{0};
  double max_requested_s{0};
  double max_applied_s{0};
};

struct State
{
  std::unordered_map<std::string, ModalityAgg> modal;
  uint64_t empty_polls{0};
  uint64_t ekf_steps{0};
  uint64_t ekf_steps_empty{0};
  uint64_t odom_pubs{0};
  uint64_t kf_pubs_valid_stamp{0};
  uint64_t kf_pubs_invalid_stamp{0};
  long int last_consumed_acq_ms{-1};
  uint64_t consumed_order_backward{0};
  uint64_t consumed_order_equal{0};
  long int last_att_consumed_ms{-1};
  long int last_alt_consumed_ms{-1};
  int max_buffer_depth_seen{0};
  LatencyAgg vis_ms;
  LatencyAgg pred_ms;
  LatencyAgg ekf_step_ms;
  LatencyAgg poll_idle_ms;
  std::vector<TraceEvent> trace;
  // TIME-B1 temporal foundations (diagnostic)
  bool state_time_authoritative{false};
  bool last_consumed_valid{false};
  int64_t last_consumed_ns{0};
  uint64_t temporal_b1_updates{0};
  // TIME-B2
  int64_t authoritative_state_time_ns{0};
  bool authoritative_state_time_valid{false};
  uint64_t meas_time_accepted{0};
  uint64_t meas_time_equal{0};
  uint64_t meas_time_invalid{0};
  uint64_t meas_time_late{0};
  uint64_t meas_time_gap_reject{0};
  uint64_t meas_time_prop_success{0};
  uint64_t meas_time_prop_failure{0};
  double meas_time_cum_requested_s{0};
  double meas_time_cum_integrated_s{0};
  uint64_t meas_time_substeps{0};
  double meas_time_max_substep_s{0};
  // TIME-B3
  uint64_t meas_b3_admitted{0};
  uint64_t meas_b3_overflow_reject{0};
  uint64_t meas_b3_attitude_selection_skip{0};
  uint64_t meas_b3_invalid_timestamp{0};
  uint64_t meas_b3_reorder_holds{0};
  uint64_t meas_b3_equal_tiebreak{0};
  uint64_t meas_b3_consumed{0};
  uint64_t meas_b3_frames_consumed{0};
  uint64_t meas_b3_worker_wake{0};
  uint64_t meas_b3_worker_idle_wait{0};
  uint64_t meas_b3_pre_enable_drop{0};
  uint64_t meas_b3_enable_buffer_clear{0};
  uint64_t meas_b3d_freq_selection_skip{0};
  uint64_t meas_b3d_logical_select{0};
  uint64_t meas_b3d_computational_overwrite{0};
  uint64_t meas_b3d_stale_arrival{0};
  uint64_t meas_b3e_prediction_only{0};
  uint64_t meas_b3e_skipped_not_due{0};
  uint64_t meas_b3e_invalid_clock{0};
  uint64_t meas_b3e_gap_skip{0};
  uint64_t meas_b3e_pred_failure{0};
  double meas_b3e_cum_requested_s{0};
  double meas_b3e_cum_integrated_s{0};
  uint64_t meas_b3e_substeps{0};
  double meas_b3e_max_substep_s{0};
  uint64_t regular_ekf_cycles_completed{0};
  int64_t state_age_ns_max{0};
  uint64_t state_age_samples{0};
  // TIME-E2 delayed horizon / bounded retention
  uint64_t meas_b3_overflow_drop_future{0};
  uint64_t meas_b3_unselected_eligible_drop{0};
  uint64_t meas_b3_cycle_selected{0};
  uint64_t meas_b3_correction_dispatch{0};
  uint64_t range_image_assoc_delta_samples{0};
  int64_t range_image_assoc_delta_ms_max{0};
  uint64_t range_image_stale_reuse_diag{0};
  uint64_t horizon_timing_samples{0};
  double last_estimation_delay_s{0.0};
  int64_t horizon_state_lag_ns_max{0};
  int64_t horizon_horizon_lag_ns_max{0};
  // B3c.1: first gap_too_large snapshot (single capture)
  bool first_gap_captured{false};
  std::string first_gap_modality;
  int64_t first_gap_meas_acq_ns{0};
  long int first_gap_modality_ms{0};
  long int first_gap_data_ms{0};
  int64_t first_gap_state_time_ns{0};
  double first_gap_dt_s{0};
  double first_gap_max_gap_s{0};
  int64_t last_prop_success_meas_ns{0};
  std::string last_prop_success_modality;
};

State g;
std::unordered_map<std::string, double> g_enqueue_mono_ms;

PredictionStats & pred_stats()
{
  static PredictionStats ps;
  return ps;
}

void lat_add(LatencyAgg & a, double ms)
{
  a.n++;
  a.sum_ms += ms;
  if (ms > a.max_ms) {
    a.max_ms = ms;
  }
  if (a.recent.size() >= 256) {
  a.recent.erase(a.recent.begin());
  }
  a.recent.push_back(ms);
}

double lat_p95(const LatencyAgg & a)
{
  if (a.recent.empty()) {
    return 0;
  }
  std::vector<double> s = a.recent;
  std::sort(s.begin(), s.end());
  const size_t idx = static_cast<size_t>(std::ceil(0.95 * s.size())) - 1;
  return s[std::min(idx, s.size() - 1)];
}

ModalityAgg & mod_agg(const char * name)
{
  return g.modal[name ? name : ""];
}

bool trace_enabled()
{
  static int cached = -1;
  if (cached < 0) {
    cached = env_truthy(std::getenv("LSLAM_TIME_DIAG_TRACE")) ? 1 : 0;
  }
  return cached == 1 && enabled();
}

void trace_push(const TraceEvent & ev)
{
  if (!trace_enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  if (g.trace.size() >= kTraceCap) {
    g.trace.erase(g.trace.begin());
    ++g_trace_drop;
  }
  g.trace.push_back(ev);
}

}  // namespace

void configure_from_param(bool param_enable)
{
  g_param_enable = param_enable;
}

bool enabled()
{
  if (g_force_test) {
    return true;
  }
  static int env_cached = -1;
  if (env_cached < 0) {
    env_cached = env_truthy(std::getenv("LSLAM_TIME_DIAG")) ? 1 : 0;
  }
  return env_cached == 1 || g_param_enable;
}

const char * summary_path()
{
  static std::string p;
  if (p.empty()) {
    const char * v = std::getenv("LSLAM_TIME_DIAG_SUMMARY_PATH");
    p = (v != nullptr && v[0] != '\0') ? v : "/tmp/lslam_time_diag_summary.json";
  }
  return p.c_str();
}

double mono_ms_now()
{
  using clock = std::chrono::steady_clock;
  return std::chrono::duration<double, std::milli>(clock::now().time_since_epoch())
    .count();
}

PredictionRecord observe_prediction_step(const PredictionObs & obs)
{
  PredictionRecord r;
  r.requested_wall_s = obs.elapsed_wall_s;
  r.after_cap_s = obs.elapsed_wall_s;
  if (r.after_cap_s > obs.mono_cam_frame_period_s) {
    r.after_cap_s = obs.mono_cam_frame_period_s;
    r.cap_active = r.requested_wall_s > obs.mono_cam_frame_period_s;
  }
  r.applied_s = r.after_cap_s;
  if (obs.data_origin == "dataset") {
    r.applied_s *= obs.x_vel_run_time;
  }
  const double min_dt = 1.0 / static_cast<double>(std::max(1, obs.max_freq_output));
  r.gate_open = r.applied_s > min_dt || !obs.data_type.empty();
  if (r.gate_open) {
    r.last_time_advanced = true;
    if (obs.receiving_data && obs.prediction_model == "noise_driven") {
      r.pred_executed = true;
    }
  }
  return r;
}

void record_prediction_step(const PredictionObs & obs, const PredictionRecord & rec)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  auto & ps = pred_stats();
  ps.step_observations++;
  if (rec.gate_open) {
    ps.gate_open++;
    ps.cum_requested_s += rec.requested_wall_s;
    if (rec.pred_executed) {
      ps.pred_executed++;
      ps.cum_applied_s += rec.applied_s;
      if (rec.applied_s > ps.max_applied_s) {
        ps.max_applied_s = rec.applied_s;
      }
    } else if (!obs.receiving_data) {
      ps.pred_skipped_not_receiving++;
    } else if (obs.prediction_model != "noise_driven") {
      ps.pred_skipped_wrong_model++;
    }
    if (rec.cap_active) {
      ps.cap_activations++;
      ps.cum_truncated_s += (rec.requested_wall_s - rec.after_cap_s);
    }
    if (rec.requested_wall_s > ps.max_requested_s) {
      ps.max_requested_s = rec.requested_wall_s;
    }
  } else {
    ps.gate_throttled++;
  }
  trace_push({mono_ms_now(), "pred", "", 0, rec.requested_wall_s, rec.applied_s});
}

void record_measurement_received(const char * modality)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  mod_agg(modality).received++;
}

void record_measurement_buffered(
  const char * modality, long int acqu_ms, bool overwritten)
{
  if (!enabled()) {
    return;
  }
  const double now = mono_ms_now();
  std::lock_guard<std::mutex> lock(g_mu);
  auto & m = mod_agg(modality);
  m.buffered++;
  if (overwritten) {
    m.overwritten++;
  }
  g_enqueue_mono_ms[modality ? modality : ""] = now;
  (void)acqu_ms;
}

void record_measurement_rejected(const char * modality, const char * reason)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  mod_agg(modality).rejected++;
  trace_push({mono_ms_now(), "reject", modality, 0, 0, 0});
  (void)reason;
}

void record_measurement_consumed(
  const char * modality, long int acqu_ms, long int last_att_ms,
  long int last_alt_ms, bool kf_stamp_valid, long int kf_source_ms)
{
  if (!enabled()) {
    return;
  }
  const double now = mono_ms_now();
  std::lock_guard<std::mutex> lock(g_mu);
  auto & m = mod_agg(modality);
  m.consumed++;
  const auto it = g_enqueue_mono_ms.find(modality ? modality : "");
  if (it != g_enqueue_mono_ms.end()) {
    lat_add(m.residence_ms, now - it->second);
    g_enqueue_mono_ms.erase(it);
  }
  if (acqu_ms > 0) {
    if (g.last_consumed_acq_ms >= 0) {
      if (acqu_ms < g.last_consumed_acq_ms) {
        g.consumed_order_backward++;
      } else if (acqu_ms == g.last_consumed_acq_ms) {
        g.consumed_order_equal++;
      }
    }
    g.last_consumed_acq_ms = acqu_ms;
  }
  if (std::strcmp(modality, "attitude") == 0 && acqu_ms > 0) {
    g.last_att_consumed_ms = acqu_ms;
  }
  if (std::strcmp(modality, "alt") == 0 && acqu_ms > 0) {
    g.last_alt_consumed_ms = acqu_ms;
  }
  (void)last_att_ms;
  (void)last_alt_ms;
  if (std::strcmp(modality, "frame") == 0) {
    trace_push({mono_ms_now(), "frame", modality, acqu_ms, 0, 0});
    (void)kf_stamp_valid;
    (void)kf_source_ms;
    (void)last_att_ms;
    (void)last_alt_ms;
  }
}

void record_empty_poll()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.empty_polls++;
}

void record_ekf_loop_step(bool initialized, const char * data_type)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.ekf_steps++;
  if (initialized && (data_type == nullptr || data_type[0] == '\0')) {
    g.ekf_steps_empty++;
  }
}

void record_stage_ms(const char * stage, double duration_ms)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  if (std::strcmp(stage, "visual") == 0) {
    lat_add(g.vis_ms, duration_ms);
  } else if (std::strcmp(stage, "prediction") == 0) {
    lat_add(g.pred_ms, duration_ms);
  } else if (std::strcmp(stage, "ekf_step") == 0) {
    lat_add(g.ekf_step_ms, duration_ms);
  } else if (std::strcmp(stage, "poll_idle") == 0) {
    lat_add(g.poll_idle_ms, duration_ms);
  }
}

void record_odometry_publish()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.odom_pubs++;
}

void record_keyframe_publish(bool source_stamp_valid, long int source_ms)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  if (source_stamp_valid) {
    g.kf_pubs_valid_stamp++;
  } else {
    g.kf_pubs_invalid_stamp++;
  }
  (void)source_ms;
}

void on_reset()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.last_consumed_acq_ms = -1;
  g.last_att_consumed_ms = -1;
  g.last_alt_consumed_ms = -1;
  g.state_time_authoritative = false;
  g.last_consumed_valid = false;
  g.last_consumed_ns = 0;
  trace_push({mono_ms_now(), "reset", "", 0, 0, 0});
}

void on_enable_transition(bool en)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  trace_push({mono_ms_now(), en ? "enable" : "disable", "", 0, 0, 0});
}

void record_temporal_b1(
  bool state_time_authoritative,
  bool last_consumed_valid,
  int64_t last_consumed_ns)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.state_time_authoritative = state_time_authoritative;
  g.last_consumed_valid = last_consumed_valid;
  g.last_consumed_ns = last_consumed_ns;
  g.temporal_b1_updates++;
}

bool test_state_time_authoritative()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.state_time_authoritative;
}

bool test_last_consumed_valid()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.last_consumed_valid;
}

int64_t test_last_consumed_ns()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.last_consumed_ns;
}

void record_temporal_b2_authoritative(int64_t state_time_ns)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.authoritative_state_time_ns = state_time_ns;
  g.authoritative_state_time_valid = true;
  g.state_time_authoritative = true;
}

void record_meas_time_equal()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_time_equal++;
  g.meas_time_accepted++;
}

void record_meas_time_late(const char * modality)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  (void)modality;
  g.meas_time_late++;
}

void record_meas_time_invalid(const char * modality)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  (void)modality;
  g.meas_time_invalid++;
}

void record_meas_time_gap_reject(const char * modality)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  (void)modality;
  g.meas_time_gap_reject++;
}

void record_meas_time_first_gap_failure(
  const char * modality,
  int64_t meas_acq_ns,
  long int modality_ms,
  long int data_ms,
  int64_t state_time_ns,
  double dt_s,
  double max_gap_s)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  if (g.first_gap_captured) {
    return;
  }
  g.first_gap_captured = true;
  g.first_gap_modality = modality ? modality : "";
  g.first_gap_meas_acq_ns = meas_acq_ns;
  g.first_gap_modality_ms = modality_ms;
  g.first_gap_data_ms = data_ms;
  g.first_gap_state_time_ns = state_time_ns;
  g.first_gap_dt_s = dt_s;
  g.first_gap_max_gap_s = max_gap_s;
}

void record_meas_time_propagation(
  double requested_s,
  double integrated_s,
  int substeps,
  double max_substep_s,
  double unaccounted_s,
  bool success)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_time_cum_requested_s += requested_s;
  g.meas_time_cum_integrated_s += integrated_s;
  g.meas_time_substeps += static_cast<uint64_t>(substeps);
  if (max_substep_s > g.meas_time_max_substep_s) {
    g.meas_time_max_substep_s = max_substep_s;
  }
  if (success) {
    g.meas_time_prop_success++;
    g.meas_time_accepted++;
  } else {
    g.meas_time_prop_failure++;
    (void)unaccounted_s;
  }
}

void record_meas_time_propagation_failure()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_time_prop_failure++;
}

void record_meas_time_last_prop_success(
  const char * modality, int64_t meas_acq_ns)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.last_prop_success_meas_ns = meas_acq_ns;
  g.last_prop_success_modality = modality ? modality : "";
}

uint64_t test_meas_accepted_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_time_accepted;
}

uint64_t test_meas_late_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_time_late;
}

uint64_t test_meas_invalid_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_time_invalid;
}

uint64_t test_meas_equal_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_time_equal;
}

uint64_t test_meas_prop_success_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_time_prop_success;
}

uint64_t test_meas_gap_reject_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_time_gap_reject;
}

void record_meas_b3_admitted(const char * modality)
{
  (void)modality;
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_admitted++;
}

void record_meas_b3_overflow_reject(const char * modality)
{
  (void)modality;
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_overflow_reject++;
}

void record_meas_b3_attitude_selection_skip()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_attitude_selection_skip++;
}

void record_meas_b3_invalid_timestamp(const char * modality)
{
  (void)modality;
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_invalid_timestamp++;
}

void record_meas_b3_reorder_hold()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_reorder_holds++;
}

void record_meas_b3_equal_tiebreak()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_equal_tiebreak++;
}

void record_meas_b3_consumed(const char * modality)
{
  (void)modality;
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_consumed++;
}

void record_meas_b3_frame_consumed()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_frames_consumed++;
}

void record_meas_b3_worker_wake()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_worker_wake++;
}

void record_meas_b3_worker_idle_wait()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_worker_idle_wait++;
}

void record_meas_b3_pre_enable_drop(const char * modality)
{
  (void)modality;
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_pre_enable_drop++;
}

void record_meas_b3_enable_buffer_clear()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_enable_buffer_clear++;
}

void record_meas_b3d_freq_selection_skip(const char * modality)
{
  (void)modality;
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3d_freq_selection_skip++;
}

void record_meas_b3d_logical_select(const char * modality)
{
  (void)modality;
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3d_logical_select++;
}

void record_meas_b3d_computational_overwrite(const char * modality)
{
  (void)modality;
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3d_computational_overwrite++;
}

void record_meas_b3d_stale_arrival(const char * modality)
{
  (void)modality;
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3d_stale_arrival++;
}

uint64_t test_meas_b3d_freq_skip_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_b3d_freq_selection_skip;
}

uint64_t test_meas_b3d_logical_select_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_b3d_logical_select;
}

void record_meas_b3e_prediction_only_propagation(
  double requested_s,
  double integrated_s,
  int substeps,
  double max_substep_s)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3e_prediction_only++;
  g.meas_b3e_cum_requested_s += requested_s;
  g.meas_b3e_cum_integrated_s += integrated_s;
  g.meas_b3e_substeps += static_cast<uint64_t>(substeps);
  g.meas_b3e_max_substep_s = std::max(g.meas_b3e_max_substep_s, max_substep_s);
}

void record_meas_b3e_skipped_not_due()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3e_skipped_not_due++;
}

void record_meas_b3e_invalid_logical_clock()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3e_invalid_clock++;
}

void record_meas_b3e_skipped_gap_too_large()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3e_gap_skip++;
}

void record_regular_ekf_cycle_completed()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.regular_ekf_cycles_completed++;
}

void record_state_age_logical_vs_authoritative(
  int64_t logical_ns, int64_t authoritative_state_ns)
{
  if (!enabled() || logical_ns < authoritative_state_ns) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  const int64_t age = logical_ns - authoritative_state_ns;
  g.state_age_samples++;
  if (age > g.state_age_ns_max) {
    g.state_age_ns_max = age;
  }
}

uint64_t test_regular_ekf_cycles_completed()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.regular_ekf_cycles_completed;
}

int64_t test_state_age_ns_max()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.state_age_ns_max;
}

void record_horizon_timing_snapshot(
  double estimation_delay_s,
  int64_t logical_ns,
  int64_t horizon_ns,
  int64_t authoritative_state_ns)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.horizon_timing_samples++;
  g.last_estimation_delay_s = estimation_delay_s;
  const int64_t lag_logical =
    logical_ns >= authoritative_state_ns ? logical_ns - authoritative_state_ns : 0;
  const int64_t lag_horizon =
    horizon_ns >= authoritative_state_ns ? horizon_ns - authoritative_state_ns : 0;
  if (lag_logical > g.horizon_state_lag_ns_max) {
    g.horizon_state_lag_ns_max = lag_logical;
  }
  if (lag_horizon > g.horizon_horizon_lag_ns_max) {
    g.horizon_horizon_lag_ns_max = lag_horizon;
  }
}

void record_meas_b3_overflow_drop_future(const char * modality)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_overflow_drop_future++;
  mod_agg(modality).rejected++;
}

void record_meas_b3_drop_unselected_eligible(const char * modality)
{
  if (!enabled()) {
    return;
  }
  (void)modality;
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_unselected_eligible_drop++;
}

void record_meas_b3_cycle_selected(const char * modality, int64_t acq_ns)
{
  if (!enabled()) {
    return;
  }
  (void)modality;
  (void)acq_ns;
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_cycle_selected++;
}

void record_meas_b3_correction_dispatch(const char * modality)
{
  if (!enabled()) {
    return;
  }
  (void)modality;
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3_correction_dispatch++;
}

void record_modality_buffer_depth(const char * modality, int depth)
{
  record_buffer_depth(depth);
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  auto & m = mod_agg(modality);
  if (static_cast<uint64_t>(depth) > m.max_buffer_depth) {
    m.max_buffer_depth = static_cast<uint64_t>(depth);
  }
}

void record_range_image_assoc_delta_ms(long int delta_ms, bool latch_used)
{
  if (!enabled() || !latch_used) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.range_image_assoc_delta_samples++;
  const long int a = std::llabs(delta_ms);
  if (a > g.range_image_assoc_delta_ms_max) {
    g.range_image_assoc_delta_ms_max = a;
  }
}

void record_range_image_stale_reuse_diag()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.range_image_stale_reuse_diag++;
}

uint64_t test_meas_b3_overflow_future_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_b3_overflow_drop_future;
}

uint64_t test_meas_b3_unselected_eligible_drop_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_b3_unselected_eligible_drop;
}

uint64_t test_horizon_samples()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.horizon_timing_samples;
}

void record_meas_b3e_prediction_only_failure()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  g.meas_b3e_pred_failure++;
}

uint64_t test_meas_b3e_prediction_only_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_b3e_prediction_only;
}

uint64_t test_meas_b3e_skipped_not_due_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_b3e_skipped_not_due;
}

uint64_t test_meas_b3_overflow_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_b3_overflow_reject;
}

uint64_t test_meas_b3_attitude_skip_count()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return g.meas_b3_attitude_selection_skip;
}

void record_buffer_depth(int depth)
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  if (depth > g.max_buffer_depth_seen) {
    g.max_buffer_depth_seen = depth;
  }
}

void maybe_periodic_flush()
{
  if (!enabled()) {
    return;
  }
  static thread_local auto next = std::chrono::steady_clock::now();
  const auto now = std::chrono::steady_clock::now();
  if (now < next) {
    return;
  }
  next = now + std::chrono::seconds(5);
  write_summary();
}

void reset_counters()
{
  std::lock_guard<std::mutex> lock(g_mu);
  g = State{};
  pred_stats() = PredictionStats{};
}

void set_enabled_for_test(bool on)
{
  g_force_test = on;
  if (!on) {
    reset_counters();
  }
}

double test_cum_cap_truncated_s()
{
  std::lock_guard<std::mutex> lock(g_mu);
  return pred_stats().cum_truncated_s;
}

static void write_json_value(
  std::ofstream & f, const char * key, uint64_t v, bool last = false)
{
  f << "    \"" << key << "\": " << v;
  f << (last ? "\n" : ",\n");
}

static void write_json_double(
  std::ofstream & f, const char * key, double v, bool last = false)
{
  f << "    \"" << key << "\": " << v;
  f << (last ? "\n" : ",\n");
}

void write_summary()
{
  if (!enabled()) {
    return;
  }
  std::lock_guard<std::mutex> lock(g_mu);
  const auto & ps = pred_stats();
  std::ofstream f(summary_path(), std::ios::trunc);
  if (!f) {
    return;
  }
  f << "{\n";
  f << "  \"schema\": \"lslam_time_diag/v1\",\n";
  f << "  \"note\": \"Diagnostic only — no authoritative EKF state timestamp.\",\n";
  f << "  \"limitations\": {\n";
  f << "    \"acq_to_consume_latency\": \"requires_callback_arrival_hook_not_full_b0\",\n";
  f << "    \"integrated_prediction_timeline_s\": \"sum of applied prediction dt only; not physical state time\",\n";
  f << "    \"truncation_recovery\": \"subsequent steps use new wall elapsed; truncated interval is not explicitly recovered\"\n";
  f << "  },\n";
  f << "  \"prediction\": {\n";
  write_json_value(f, "step_observations", ps.step_observations);
  write_json_value(f, "gate_open", ps.gate_open);
  write_json_value(f, "gate_throttled", ps.gate_throttled);
  write_json_value(f, "pred_executed", ps.pred_executed);
  write_json_value(f, "pred_skipped_not_receiving", ps.pred_skipped_not_receiving);
  write_json_value(f, "pred_skipped_wrong_model", ps.pred_skipped_wrong_model);
  write_json_value(f, "cap_activations", ps.cap_activations);
  write_json_double(f, "cum_requested_wall_s", ps.cum_requested_s);
  write_json_double(f, "cum_applied_pred_s", ps.cum_applied_s);
  write_json_double(f, "cum_cap_truncated_s", ps.cum_truncated_s);
  write_json_double(f, "max_requested_wall_s", ps.max_requested_s);
  write_json_double(f, "max_applied_pred_s", ps.max_applied_s, true);
  f << "  },\n";
  f << "  \"ordering\": {\n";
  write_json_value(f, "consumed_backward", g.consumed_order_backward);
  write_json_value(f, "consumed_equal", g.consumed_order_equal, true);
  f << "  },\n";
  f << "  \"polling\": {\n";
  write_json_value(f, "empty_polls", g.empty_polls);
  write_json_value(f, "ekf_steps", g.ekf_steps);
  write_json_value(f, "ekf_steps_empty_datatype", g.ekf_steps_empty, true);
  f << "  },\n";
  f << "  \"output\": {\n";
  write_json_value(f, "odom_publish", g.odom_pubs);
  write_json_value(f, "kf_valid_source_stamp", g.kf_pubs_valid_stamp);
  write_json_value(f, "kf_invalid_source_stamp", g.kf_pubs_invalid_stamp, true);
  f << "  },\n";
  f << "  \"compute_ms\": {\n";
  f << "    \"visual\": {\"n\": " << g.vis_ms.n << ", \"mean\": "
    << (g.vis_ms.n ? g.vis_ms.sum_ms / g.vis_ms.n : 0) << ", \"p95\": "
    << lat_p95(g.vis_ms) << ", \"max\": " << g.vis_ms.max_ms << "},\n";
  f << "    \"ekf_step\": {\"n\": " << g.ekf_step_ms.n << ", \"mean\": "
    << (g.ekf_step_ms.n ? g.ekf_step_ms.sum_ms / g.ekf_step_ms.n : 0)
    << ", \"max\": " << g.ekf_step_ms.max_ms << "}\n";
  f << "  },\n";
  f << "  \"modalities\": {\n";
  bool first = true;
  for (const auto & kv : g.modal) {
    if (!first) {
      f << ",\n";
    }
    first = false;
    const auto & m = kv.second;
    f << "    \"" << kv.first << "\": {"
      << "\"received\": " << m.received
      << ", \"buffered\": " << m.buffered
      << ", \"overwritten\": " << m.overwritten
      << ", \"consumed\": " << m.consumed
      << ", \"rejected\": " << m.rejected
      << ", \"residence_ms_mean\": "
      << (m.residence_ms.n ? m.residence_ms.sum_ms / m.residence_ms.n : 0)
      << "}";
  }
  if (g.modal.empty()) {
    f << "    \"_empty\": true";
  }
  f << "\n  },\n";
  f << "  \"buffer_depth_max_seen\": " << g.max_buffer_depth_seen << ",\n";
  f << "  \"temporal_b1\": {\n";
  f << "    \"state_time_authoritative\": "
    << (g.state_time_authoritative ? "true" : "false") << ",\n";
  f << "    \"last_consumed_meas_time_valid\": "
    << (g.last_consumed_valid ? "true" : "false") << ",\n";
  f << "    \"last_consumed_meas_time_ns\": " << g.last_consumed_ns << ",\n";
  f << "    \"updates\": " << g.temporal_b1_updates << ",\n";
  f << "    \"note\": \"state_time_authoritative true only on opt-in measurement prediction path\"\n";
  f << "  },\n";
  f << "  \"temporal_b2\": {\n";
  f << "    \"authoritative_state_time_ns\": " << g.authoritative_state_time_ns << ",\n";
  f << "    \"authoritative_state_time_valid\": "
    << (g.authoritative_state_time_valid ? "true" : "false") << ",\n";
  f << "    \"meas_accepted\": " << g.meas_time_accepted << ",\n";
  f << "    \"meas_equal_timestamp\": " << g.meas_time_equal << ",\n";
  f << "    \"meas_invalid_timestamp\": " << g.meas_time_invalid << ",\n";
  f << "    \"meas_late\": " << g.meas_time_late << ",\n";
  f << "    \"meas_gap_reject\": " << g.meas_time_gap_reject << ",\n";
  f << "    \"prop_success\": " << g.meas_time_prop_success << ",\n";
  f << "    \"prop_failure\": " << g.meas_time_prop_failure << ",\n";
  f << "    \"cum_requested_physical_s\": " << g.meas_time_cum_requested_s << ",\n";
  f << "    \"cum_integrated_physical_s\": " << g.meas_time_cum_integrated_s << ",\n";
  f << "    \"prediction_substeps\": " << g.meas_time_substeps << ",\n";
  f << "    \"max_substep_s\": " << g.meas_time_max_substep_s << "\n";
  f << "  },\n";
  f << "  \"temporal_b3\": {\n";
  f << "    \"admitted\": " << g.meas_b3_admitted << ",\n";
  f << "    \"overflow_reject\": " << g.meas_b3_overflow_reject << ",\n";
  f << "    \"attitude_selection_skip\": " << g.meas_b3_attitude_selection_skip << ",\n";
  f << "    \"invalid_timestamp\": " << g.meas_b3_invalid_timestamp << ",\n";
  f << "    \"reorder_holds\": " << g.meas_b3_reorder_holds << ",\n";
  f << "    \"equal_tiebreak\": " << g.meas_b3_equal_tiebreak << ",\n";
  f << "    \"consumed\": " << g.meas_b3_consumed << ",\n";
  f << "    \"frames_consumed\": " << g.meas_b3_frames_consumed << ",\n";
  f << "    \"worker_wake\": " << g.meas_b3_worker_wake << ",\n";
  f << "    \"worker_idle_wait\": " << g.meas_b3_worker_idle_wait << ",\n";
  f << "    \"pre_enable_drop\": " << g.meas_b3_pre_enable_drop << ",\n";
  f << "    \"enable_buffer_clear\": " << g.meas_b3_enable_buffer_clear << "\n";
  f << "  },\n";
  f << "  \"temporal_b3d\": {\n";
  f << "    \"freq_selection_skip\": " << g.meas_b3d_freq_selection_skip << ",\n";
  f << "    \"logical_select\": " << g.meas_b3d_logical_select << ",\n";
  f << "    \"computational_overwrite\": " << g.meas_b3d_computational_overwrite
    << ",\n";
  f << "    \"stale_arrival\": " << g.meas_b3d_stale_arrival << "\n";
  f << "  },\n";
  f << "  \"temporal_b3e\": {\n";
  f << "    \"prediction_only_executed\": " << g.meas_b3e_prediction_only << ",\n";
  f << "    \"skipped_not_due\": " << g.meas_b3e_skipped_not_due << ",\n";
  f << "    \"invalid_logical_clock\": " << g.meas_b3e_invalid_clock << ",\n";
  f << "    \"skipped_gap_too_large\": " << g.meas_b3e_gap_skip << ",\n";
  f << "    \"propagation_failure\": " << g.meas_b3e_pred_failure << ",\n";
  f << "    \"cum_requested_physical_s\": " << g.meas_b3e_cum_requested_s << ",\n";
  f << "    \"cum_integrated_physical_s\": " << g.meas_b3e_cum_integrated_s << ",\n";
  f << "    \"prediction_substeps\": " << g.meas_b3e_substeps << ",\n";
  f << "    \"max_substep_s\": " << g.meas_b3e_max_substep_s << "\n";
  f << "  },\n";
  f << "  \"temporal_b3e2c\": {\n";
  f << "    \"regular_ekf_cycles_completed\": "
    << g.regular_ekf_cycles_completed << ",\n";
  f << "    \"state_age_ns_max\": " << g.state_age_ns_max << ",\n";
  f << "    \"state_age_samples\": " << g.state_age_samples << "\n";
  f << "  },\n";
  f << "  \"temporal_e2\": {\n";
  f << "    \"estimation_delay_s\": " << g.last_estimation_delay_s << ",\n";
  f << "    \"horizon_timing_samples\": " << g.horizon_timing_samples << ",\n";
  f << "    \"state_lag_logical_ns_max\": " << g.horizon_state_lag_ns_max
    << ",\n";
  f << "    \"state_lag_horizon_ns_max\": " << g.horizon_horizon_lag_ns_max
    << ",\n";
  f << "    \"overflow_drop_future\": " << g.meas_b3_overflow_drop_future
    << ",\n";
  f << "    \"unselected_eligible_drop\": "
    << g.meas_b3_unselected_eligible_drop << ",\n";
  f << "    \"cycle_selected\": " << g.meas_b3_cycle_selected << ",\n";
  f << "    \"correction_dispatch\": " << g.meas_b3_correction_dispatch << ",\n";
  f << "    \"range_image_delta_ms_max\": "
    << g.range_image_assoc_delta_ms_max << ",\n";
  f << "    \"range_image_stale_reuse_diag\": "
    << g.range_image_stale_reuse_diag << "\n";
  f << "  },\n";
  f << "  \"first_gap_failure\": {\n";
  f << "    \"captured\": " << (g.first_gap_captured ? "true" : "false") << ",\n";
  f << "    \"modality\": \"" << g.first_gap_modality << "\",\n";
  f << "    \"meas_acq_ns\": " << g.first_gap_meas_acq_ns << ",\n";
  f << "    \"meas_acq_ms\": " << g.first_gap_modality_ms << ",\n";
  f << "    \"data_legacy_ms\": " << g.first_gap_data_ms << ",\n";
  f << "    \"state_time_ns\": " << g.first_gap_state_time_ns << ",\n";
  f << "    \"dt_s\": " << g.first_gap_dt_s << ",\n";
  f << "    \"max_gap_s\": " << g.first_gap_max_gap_s << ",\n";
  f << "    \"last_prop_success_meas_ns\": " << g.last_prop_success_meas_ns
    << ",\n";
  f << "    \"last_prop_success_modality\": \""
    << g.last_prop_success_modality << "\"\n";
  f << "  },\n";
  f << "  \"trace_overflow_drops\": " << g_trace_drop << "\n";
  f << "}\n";
}

}  // namespace time_diag
}  // namespace localslam