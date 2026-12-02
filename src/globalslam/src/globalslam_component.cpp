// Copyright 2016 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "globalslam_component.hpp"
#include "rclcpp/rclcpp.hpp"
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif
#include "../../common/Transforms/quat2R.hpp"
#include "gmap.hpp"
#include "gmap_landmark_identity.hpp"
#include "gmap_map_clone.hpp"
#include "gmap_authoritative_read.hpp"
#include "gmap_m7_runtime_diag.hpp"
#include "gmap_authoritative_loop.hpp"
#include "gmap_deferred_proposal.hpp"
#include "gmap_loop_proposal.hpp"
#include "gmap_revisit_shadow_log.hpp"
#include "gmap_consensus_acquisition.hpp"
#include "cloop_consensus_shadow.hpp"
#include "../../common/Transforms/Ra2b_TO_Quat_a2b.hpp"
#include "aux_functions.hpp"
#include "../../common/ros_slam_identity.hpp"

#include <chrono>
#include <cmath>
#include <fstream>
#include <future>

using namespace std;
using std::placeholders::_1;
using std::placeholders::_2;

namespace globalslam
{

Gslam::Gslam(const rclcpp::NodeOptions & options)
: Node("gslam", options)
{
  setParameters();

  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  PAR.Adaptive_revisit_shadow_enabled =
    declare_parameter("Adaptive_revisit_shadow_enabled", false, startup);
  if (PAR.Adaptive_revisit_shadow_enabled) {
    RCLCPP_INFO(get_logger(), "Adaptive revisit shadow enabled: directional_v1, operational graph retained");
  }
  experimental_revisit_ = declare_parameter("Experimental_revisit_enabled", true, startup);
  const bool acquisition_multi_candidate =
    declare_parameter("Consensus_acquisition_multi_candidate_enabled", false, startup);
  if (declare_parameter("Consensus_acquisition_enabled", false, startup)) {
    if (!experimental_revisit_) {
      throw std::invalid_argument("Consensus_acquisition_enabled requires Experimental_revisit_enabled");
    }
    const auto * path = std::getenv("GSLAM_CONSENSUS_ACQUISITION_DIR");
    if (!path || !*path) {
      throw std::invalid_argument("Consensus_acquisition_enabled requires GSLAM_CONSENSUS_ACQUISITION_DIR");
    }
    gmap_consensus_acquisition::Options acquisition_options;
    acquisition_options.multi_candidate = acquisition_multi_candidate;
    consensus_acquisition_ = std::make_unique<gmap_consensus_acquisition::Run>(
      std::filesystem::path(path) / "consensus_acquisition.jsonl",
      gmap_consensus_acquisition::output_limit_bytes, acquisition_options);
    RCLCPP_INFO(get_logger(),
      "Consensus acquisition enabled: visual transactions suppressed%s",
      acquisition_multi_candidate ? " (multi-candidate coherent window)" : "");
  } else if (acquisition_multi_candidate) {
    throw std::invalid_argument(
      "Consensus_acquisition_multi_candidate_enabled requires Consensus_acquisition_enabled");
  }
  // A7: Family C direction_median default; "relative" remains selectable (A5d legacy).
  cloop_consensus_shadow::AgreementConfig agreement_config;
  const auto agreement_mode =
    declare_parameter<std::string>("Consensus_agreement_mode", "direction_median", startup);
  agreement_config.theta_max_deg =
    declare_parameter<double>("Consensus_direction_max_deg", 25.0, startup);
  agreement_config.magnitude_factor =
    declare_parameter<double>("Consensus_magnitude_factor", 3.0, startup);
  if (agreement_mode == "relative") {
    agreement_config.mode = cloop_consensus_shadow::AgreementMode::Relative;
  } else if (agreement_mode == "direction_median") {
    agreement_config.mode = cloop_consensus_shadow::AgreementMode::DirectionMedian;
  } else {
    throw std::invalid_argument(
      "Consensus_agreement_mode must be 'relative' or 'direction_median'");
  }
  agreement_config.validate();

  if (declare_parameter("Consensus_shadow_enabled", false, startup)) {
    if (!experimental_revisit_) {
      throw std::invalid_argument("Consensus_shadow_enabled requires Experimental_revisit_enabled");
    }
    consensus_shadow_ = std::make_unique<cloop_consensus_shadow::Shadow>(
      std::getenv("GSLAM_CONSENSUS_SHADOW_DIR"), agreement_config);
    RCLCPP_INFO(get_logger(), "CLOOP consensus shadow enabled (%s, agreement=%s)",
      consensus_acquisition_ ? "acquisition" : "normal graph dispatch",
      agreement_config.mode_name());
  }
  consensus_operational_ = declare_parameter("Consensus_operational_enabled", true, startup);
  if (consensus_operational_) {
    if (!experimental_revisit_) {
      throw std::invalid_argument("Consensus_operational_enabled requires Experimental_revisit_enabled");
    }
    if (consensus_acquisition_) {
      throw std::invalid_argument(
        "Consensus_operational_enabled is incompatible with Consensus_acquisition_enabled");
    }
    if (!consensus_shadow_) {
      consensus_shadow_ = std::make_unique<cloop_consensus_shadow::Shadow>(
        std::getenv("GSLAM_CONSENSUS_SHADOW_DIR"), agreement_config);
    }
    RCLCPP_INFO(get_logger(),
      "CLOOP operational consensus enabled: min_support=3, immediate, agreement=%s",
      agreement_config.mode_name());
  }
  const auto budget = [&](const char * name, int value, int limit) {
      return static_cast<int>(std::clamp<int64_t>(declare_parameter<int>(name, value, startup), 1, limit));
    };
  revisit_match_budget_ = budget("Experimental_revisit_match_count", 2, 16);
  revisit_pnp_budget_ = budget("Experimental_revisit_pnp_count", 1, 8);
  revisit_appearance_ms_ = budget("Experimental_revisit_appearance_ms", 25, 500);
  revisit_pnp_ms_ = budget("Experimental_revisit_pnp_ms", 20, 500);
  revisit_.trace = experimental_revisit_ && (consensus_acquisition_ || gmap_revisit_shadow::directory());
  if (experimental_revisit_) {
    RCLCPP_INFO(get_logger(),
      "Experimental revisit enabled: matches=%d appearance_ms=%d pnp=%d pnp_ms=%d "
      "queries=%zu candidates=%zu retry=%zu expiry_kf=%llu expiry_s=%lld",
      revisit_match_budget_, revisit_appearance_ms_, revisit_pnp_budget_, revisit_pnp_ms_,
      cloop_revisit::query_capacity, cloop_revisit::candidate_capacity, cloop_revisit::retry_capacity,
      static_cast<unsigned long long>(cloop_revisit::max_age),
      static_cast<long long>(cloop_revisit::residence.count()));
  }

  sub_Kf_ = this->create_subscription<interfaces::msg::Kf>(
    "Kf_topic", 10, std::bind(&Gslam::Kf_callback, this, _1));
  sub_Kf_cl_ = this->create_subscription<interfaces::msg::Kf>(
    "Kf_cl_topic", 10, std::bind(&Gslam::Kf_cl_callback, this, _1));

  {
    rclcpp::QoS qos_ref(rclcpp::KeepLast(1));
    qos_ref.reliable();
    qos_ref.transient_local();
    sub_estimator_ref_ =
      this->create_subscription<interfaces::msg::EstimatorReference>(
        estimator_reference_topic_, qos_ref,
        std::bind(&Gslam::EstimatorReference_callback, this, _1));
  }

  srv_globalslam_run_ = this->create_service<interfaces::srv::SimpleServ>(
    "globalslam_run_service",
    std::bind(&Gslam::Handle_globalslam_run_service, this, _1, _2));
  srv_enable_ = this->create_service<std_srvs::srv::SetBool>(
    "~/enable", std::bind(&Gslam::Handle_enable_service, this, _1, _2));
  srv_reset_ = this->create_service<std_srvs::srv::Trigger>(
    "~/reset", std::bind(&Gslam::Handle_reset_service, this, _1, _2));

  client_local_slam_pos_update_ =
    this->create_client<interfaces::srv::LSposUpdate>("local_slam_pos_update");
  client_control_run_ =
    this->create_client<interfaces::srv::SimpleServ>("control_run_service");
  client_correction_coord_ =
    this->create_client<interfaces::srv::CorrectionCoordinate>(
      "control_correction_coordinate");
  {
    rclcpp::QoS qos_corr(rclcpp::KeepLast(1));
    qos_corr.reliable();
    qos_corr.transient_local();
    sub_correction_applied_ =
      this->create_subscription<interfaces::msg::CorrectionApplied>(
        correction_applied_topic_, qos_corr,
        std::bind(&Gslam::CorrectionApplied_callback, this, _1));
    sub_correction_feedback_accepted_ =
      this->create_subscription<interfaces::msg::CorrectionFeedbackAccepted>(
        correction_feedback_accepted_topic_, qos_corr,
        std::bind(&Gslam::CorrectionFeedbackAccepted_callback, this, _1));
  }

  pub_gmap_data_ = create_publisher<interfaces::msg::Gmap>("gmap_data_topic", 10);

  // Transient-local so late RViz2/Plot2 subscribers receive the last snapshot.
  {
    rclcpp::QoS qos_viz(rclcpp::KeepLast(1));
    qos_viz.reliable();
    qos_viz.transient_local();
    pub_global_keyframes_ =
      create_publisher<nav_msgs::msg::Path>("~/global_keyframes", qos_viz);
    pub_global_landmarks_ =
      create_publisher<sensor_msgs::msg::PointCloud2>("~/global_landmarks", qos_viz);
    pub_global_loop_committed_ =
      create_publisher<interfaces::msg::GlobalLoopCommitted>(
        "~/global_loop_committed", qos_viz);
  }

  // Flags before workers start (workers read these).
  new_kf_cl = false;
  loop_closed_flag = false;
  gmap_get_log_flag = false;
  cloop_get_log_flag = false;
  rechome_flag = false;
  rechome_begin_flag_ = false;
  home_capture_active_ = false;
  home_capture_finalize_pending_ = false;
  home_capture_finalize_done_ = false;
  home_capture_finalize_result_ = false;
  home_capture_finalize_idle_iters_ = 0;
  home_capture_finalize_wait_iters_ = 0;
  home_capture_invalidate_ = false;
  activate_CL_flag = false;
  workers_run_ = true;
  {
    const auto t = static_cast<uint64_t>(
      std::chrono::steady_clock::now().time_since_epoch().count());
    correction_boot_nonce_ = static_cast<uint32_t>(
      (t ^ static_cast<uint64_t>(reinterpret_cast<uintptr_t>(this))) & 0xffffffffu);
    if (correction_boot_nonce_ == 0) {
      correction_boot_nonce_ = 1;
    }
  }

  gmap_loop_ = std::thread(&Gslam::GMAP_LOOP, this);
  cloop_loop_ = std::thread(&Gslam::CLOOP_LOOP, this);

  RCLCPP_INFO(
    this->get_logger(),
    "Gslam ready: G6d matrix [%s] estimator_reference=%s "
    "accept_missing_source_stamp=%d public_frame=%s "
    "birth_reproj_gate=%d max_rms_px=%.3f relative_kf_pose=%d hybrid_z_abs=%d "
    "Path/cloud body-origin keyframes + sparse landmarks "
    "(GS restart does not replay past KFs — prior global map/home not reconstructed). "
    "Enable processing: ros2 service call /gslam/enable std_srvs/srv/SetBool \"{data: true}\"",
    run_ctrl_.sources.matrix_summary().c_str(),
    estimator_reference_topic_.c_str(),
    accept_missing_source_stamp_ ? 1 : 0,
    public_frame_id_.c_str(),
    PAR.Init_birth_reproj_gate_enable ? 1 : 0,
    PAR.Init_birth_reproj_max_rms_px,
    PAR.Init_relative_kf_pose_enable ? 1 : 0,
    PAR.Init_hybrid_kf_z_absolute_enable ? 1 : 0);
}

Gslam::~Gslam()
{
  stop_workers();
  if (consensus_acquisition_) {
    Flush_revisit_events();
    consensus_acquisition_->summary(revisit_.lost_trace_rows);
  }
}

void Gslam::stop_workers()
{
  workers_run_ = false;
  if (gmap_loop_.joinable()) {
    gmap_loop_.join();
  }
  if (cloop_loop_.joinable()) {
    cloop_loop_.join();
  }
}

void Gslam::clear_pending_keyframes_locked()
{
  Kf_buffer.clear();
  new_kf_cl = false;
  loop_closed_flag = false;
  cloop_last_extract_seq_ = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    proposal_slot_.reset();
    deferred_proposal_.reset();
    proposal_outcome_slot_.reset();
    deferred_active_cycles_ = 0;
    last_processed_proposal_id_ = 0;
  }
  ++map_lifetime_;
  if (experimental_revisit_) {
    revisit_.invalidate();
  }
  correction_epoch_ = 0;
  admitted_cloop_q_.clear();
  {
    std::lock_guard<std::mutex> lock(mutex_cloop_processed_);
    cloop_processed_closing_ids_.clear();
  }
  closing_query_generation_.fetch_add(1);
  if (consensus_acquisition_) {
    try {
      consensus_acquisition_->invalidate(
        {map_lifetime_, closing_query_generation_.load(), correction_epoch_, auth_map_seq_}, "reset");
    } catch (...) { consensus_acquisition_->loss(); }
  }
}

void Gslam::clear_for_reference_change(const char * reason)
{
  {
    std::lock_guard<std::mutex> lock(mutex_corr_barrier_);
    g6b_fb::clear_txn(pending_corr_txn_);
    early_feedback_ids_.clear();
    Cancel_feedback_timeout_timer();
  }

  uint64_t gen = 0;
  {
    std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
    std::lock_guard<std::mutex> lock_kf(mutex_rx_kf);
    std::lock_guard<std::mutex> lock_cl(mutex_rx_kf_cl);
    std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
    run_ctrl_.request_reset();
    gen = run_ctrl_.reset_generation;
    seen_keyframe_ids_.clear();
    clear_pending_keyframes_locked();
    // Authoritative clear is performed on the GMAP worker via reinit + InitGmap.
    ++auth_map_seq_;
  }
  {
    std::lock_guard<std::mutex> lock_q(mutex_home_capture_q_);
    home_capture_kf_q_.clear();
  }
  {
    std::lock_guard<std::mutex> lock_rh(mutex_rechome);
    home_capture_active_ = false;
    home_capture_finalize_pending_ = false;
    home_capture_finalize_done_ = false;
    home_capture_finalize_result_ = false;
    home_capture_invalidate_ = false;
    rechome_begin_flag_ = false;
    rechome_flag = false;
  }
  // Clear latched Path/cloud so late subscribers cannot see prior-epoch geometry.
  Publish_empty_standard_viz(gen);
  RCLCPP_INFO(
    this->get_logger(),
    "Gslam cleared for reference change (%s); generation=%llu "
    "(in-flight steps cannot commit across this generation; standard viz emptied)",
    reason, static_cast<unsigned long long>(gen));
}

void Gslam::request_reset()
{
  clear_for_reference_change("~/reset or SimpleServ 'i'");
}

void Gslam::Queue_visual_sync_cmd(const VisualSyncCmd & cmd)
{
  std::lock_guard<std::mutex> lock(mutex_visual_sync_);
  // Applied/Open must not be overwritten by a stale Suspend from an older txn.
  if (visual_sync_cmd_.kind != VisualSyncCmdKind::None &&
    cmd.kind == VisualSyncCmdKind::Suspend &&
    (visual_sync_cmd_.kind == VisualSyncCmdKind::Applied ||
     visual_sync_cmd_.kind == VisualSyncCmdKind::Open))
  {
    return;
  }
  visual_sync_cmd_ = cmd;
}

void Gslam::Drain_visual_sync_cmd(GMAP & gmap)
{
  VisualSyncCmd cmd;
  {
    std::lock_guard<std::mutex> lock(mutex_visual_sync_);
    cmd = visual_sync_cmd_;
    visual_sync_cmd_ = VisualSyncCmd{};
  }
  switch (cmd.kind) {
    case VisualSyncCmdKind::Suspend:
      gmap.Sync_admit_suspend();
      break;
    case VisualSyncCmdKind::Open:
      gmap.Sync_admit_open();
      RCLCPP_INFO(
        this->get_logger(),
        "SYNC_FAILED / not applied correction_id=%llu — admit open, no rebase",
        static_cast<unsigned long long>(cmd.correction_id));
      break;
    case VisualSyncCmdKind::Applied: {
      gmap.Sync_on_local_applied(cmd.dx, cmd.dy, cmd.watermark);
      // M7.7.2: confirmed Local apply invalidates pre-sync closing queries.
      const uint64_t cq =
        closing_query_generation_.fetch_add(1) + 1;
      admitted_cloop_q_.invalidate_all_as_obsolete();
      if (experimental_revisit_) {
        revisit_.invalidate();
        if (consensus_acquisition_) {
          try {
            consensus_acquisition_->invalidate(
              {map_lifetime_, cq, correction_epoch_, auth_map_seq_}, "local_sync");
          } catch (...) { consensus_acquisition_->loss(); }
        }
      }
      {
        std::lock_guard<std::mutex> lock(mutex_cloop_processed_);
        cloop_processed_closing_ids_.clear();
      }
      RCLCPP_INFO(
        this->get_logger(),
        "SYNC_COMPLETE correction_id=%llu rebased d=[%.4f %.4f] watermark=%llu "
        "cq_gen=%llu",
        static_cast<unsigned long long>(cmd.correction_id),
        cmd.dx, cmd.dy,
        static_cast<unsigned long long>(cmd.watermark),
        static_cast<unsigned long long>(cq));
      break;
    }
    case VisualSyncCmdKind::None:
      break;
  }
}

std::optional<gmap_admitted_cloop::Eligibility> Gslam::Pop_visual_query(uint64_t lifetime)
{
  // Do not let a generation change and a fresh admission interleave with pop.
  std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
  if (lifetime != map_lifetime_) {
    return std::nullopt;
  }
  return admitted_cloop_q_.try_pop(lifetime, closing_query_generation_.load());
}

bool Gslam::Install_detection_for_query(
  CLOOP & cloop, uint64_t lifetime, uint64_t epoch,
  const gmap_admitted_cloop::Eligibility * visual)
{
  const uint64_t wait_start = gmap_m7_runtime_diag::now_ns();
  uint64_t copy_start, copy_end, sequence;
  std::size_t keyframes, landmarks, observations = 0;
  {
    std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
    copy_start = gmap_m7_runtime_diag::now_ns();
    if (visual && (visual->map_lifetime != map_lifetime_ ||
      visual->closing_query_generation != closing_query_generation_.load()))
    {
      gmap_m7_runtime_diag::log_funnel(
        "eligibility_rejected", visual->keyframe_id, visual->map_lifetime,
        visual->closing_query_generation, "obsolete_before_install");
      return false;
    }
    if (auth_gmap_ == nullptr) {
      return false;
    }
    GLOBAL_MAP owned;
    auth_gmap_->Extract_detection_snapshot(owned);
    sequence = cloop_last_extract_seq_ = auth_map_seq_;
    keyframes = owned.KeyFDATA.size();
    landmarks = owned.AnchorsDATA.size();
    for (const auto & kf : owned.KeyFDATA) {
      observations += kf.Matched_landmark_ids.size();
    }
    copy_end = gmap_m7_runtime_diag::now_ns();

    // The Local-apply/reset boundary uses this same map lock. Install the
    // popped provenance with its snapshot; PnP runs after releasing the lock.
    cloop.Install_detection_extract(std::move(owned),
      gmap_revisit_shadow::directory() ? std::optional<uint64_t>{sequence} : std::nullopt);
    if (visual) {
      cloop.Set_map_lifetime_and_epoch(visual->map_lifetime, epoch);
      cloop.Set_closing_query_generation(visual->closing_query_generation);
      std::lock_guard<std::mutex> lock_processed(mutex_cloop_processed_);
      cloop_processed_closing_ids_.insert(visual->keyframe_id);
    } else {
      cloop.Set_map_lifetime_and_epoch(lifetime, epoch);
      cloop.Set_closing_query_generation(closing_query_generation_.load());
    }
  }
  gmap_m7_runtime_diag::log_extract(
    "cloop_detection", copy_start - wait_start, copy_end - copy_start, keyframes,
    landmarks, observations, sequence, visual ? visual->map_lifetime : lifetime);
  return true;
}

bool Gslam::Publish_detection_result(CLOOP & cloop, uint64_t * proposal_id)
{
  cloop.Clear_detection_extract();
  gmap_loop::LoopProposal prop;
  bool submitted = false;
  if (cloop.Take_pending_proposal(prop)) {
    const uint64_t pid = prop.proposal_id;
    if (proposal_id) {
      *proposal_id = pid;
    }
    const char * reason = "proposal_queue_busy_or_duplicate";
    submitted = Try_submit_proposal(std::move(prop), &reason);
    if (!submitted) {
      gmap_loop::ProposalOutcome rej;
      rej.proposal_id = pid;
      rej.state = gmap_loop::ProposalState::Rejected;
      rej.reason = reason;
      cloop.Apply_proposal_outcome(rej);
      RCLCPP_WARN(
        this->get_logger(), "Dropped loop proposal %llu (%s)",
        static_cast<unsigned long long>(pid), reason);
    }
  }
  Deliver_proposal_outcomes(cloop);
  cloop.Set_close_loop_state(false);
  return submitted;
}

bool Gslam::Try_submit_proposal(gmap_loop::LoopProposal && prop, const char ** rejection_reason)
{
  // Serialize the validity check and publication against apply and reset.
  std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
  std::lock_guard<std::mutex> lock(mutex_proposal_);
  if (consensus_acquisition_ && prop.kind == gmap_loop::Kind::Visual) {
    if (rejection_reason) { *rejection_reason = "acquisition_visual_suppressed"; }
    return false;
  }
  if (prop.proposal_id == 0) {
    return false;
  }
  if (prop.proposal_id == last_processed_proposal_id_) {
    return false;
  }
  if (proposal_slot_.has_value() || deferred_proposal_.has_value()) {
    return false;
  }
  // M7.7.2: reject in-flight detection that crossed a Local sync boundary.
  if (prop.kind == gmap_loop::Kind::Visual &&
    (prop.closing_query_generation != closing_query_generation_.load() ||
    prop.map_lifetime != map_lifetime_))
  {
    if (rejection_reason) {
      *rejection_reason = prop.map_lifetime != map_lifetime_ ?
        "obsolete_map_lifetime" : "obsolete_closing_query_generation";
    }
    RCLCPP_WARN(
      this->get_logger(),
      "Rejected obsolete closing-query proposal %llu cq_gen=%llu current=%llu",
      static_cast<unsigned long long>(prop.proposal_id),
      static_cast<unsigned long long>(prop.closing_query_generation),
      static_cast<unsigned long long>(closing_query_generation_.load()));
    return false;
  }
  if (prop.kind != gmap_loop::Kind::Visual) {
    prop.map_lifetime = map_lifetime_;
  }
  prop.correction_epoch = correction_epoch_;
  proposal_slot_ = std::move(prop);
  return true;
}

void Gslam::Deliver_proposal_outcomes(CLOOP & cloop)
{
  std::optional<gmap_loop::ProposalOutcome> out;
  {
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    if (proposal_outcome_slot_.has_value()) {
      out = std::move(*proposal_outcome_slot_);
      proposal_outcome_slot_.reset();
    }
  }
  if (out.has_value()) {
    if (experimental_revisit_) {
      std::lock_guard<std::mutex> lock(mutex_get_gm);
      revisit_.note(cloop_revisit::EventType::AuthoritativeOutcome, {}, 0, 0, 0,
        auth_map_seq_, out->proposal_id, 0, gmap_loop::state_name(out->state));
    }
    if (consensus_operational_ && consensus_shadow_) {
      using gmap_loop::ProposalState;
      if (out->state == ProposalState::Rejected ||
        out->state == ProposalState::CorrectionFailed)
      {
        consensus_shadow_->note_operational_rejection(
          out->reason.empty() ? gmap_loop::state_name(out->state) : out->reason.c_str());
      }
    }
    cloop.Apply_proposal_outcome(*out);
  }
}

void Gslam::Process_authoritative_proposals(
  GMAP & gmap, uint64_t step_gen, gmap_authoritative_loop::Route route,
  gmap_authoritative_loop::ConsolidationStageCheck stage_check)
{
  const bool consolidate = route == gmap_authoritative_loop::Route::ConsolidateOnly;
  // Prefer deferred (waiting for closing KF), else new slot.
  std::optional<gmap_loop::LoopProposal> prop;
  bool from_deferred = false;
  {
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    if (deferred_proposal_.has_value()) {
      prop = std::move(*deferred_proposal_);
      deferred_proposal_.reset();
      from_deferred = true;
    } else if (proposal_slot_.has_value()) {
      prop = std::move(*proposal_slot_);
      proposal_slot_.reset();
      deferred_active_cycles_ = 0;
    }
    if (!prop.has_value() || prop->proposal_id == last_processed_proposal_id_) {
      return;
    }
  }
  (void)from_deferred;
  if (consensus_acquisition_ && prop->kind == gmap_loop::Kind::Visual) {
    gmap_loop::ProposalOutcome out;
    out.proposal_id = prop->proposal_id;
    out.state = gmap_loop::ProposalState::Rejected;
    out.reason = "acquisition_visual_suppressed";
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    proposal_outcome_slot_ = out;
    last_processed_proposal_id_ = prop->proposal_id;
    deferred_active_cycles_ = 0;
    return;
  }

  const bool shadow = prop->kind == gmap_loop::Kind::Visual && gmap_revisit_shadow::directory();
  const auto lifecycle_log = [&](const char * reason) {
      if (shadow) {
        gmap_revisit_shadow::log("lifecycle", [&](auto & record) {
          gmap_revisit_shadow::provenance(record, *prop);
          record.put("revalidation", "not_exercised");
          record.put("reason", reason);
          if (consolidate) {
            record.put("route", "consolidate_only");
          }
        });
      }
    };
  if (prop->kind == gmap_loop::Kind::Visual &&
    prop->closing_query_generation != closing_query_generation_.load())
  {
    gmap_loop::ProposalOutcome out;
    out.proposal_id = prop->proposal_id;
    out.state = consolidate ? gmap_loop::ProposalState::ConsolidationRejectedObsolete :
      gmap_loop::ProposalState::Rejected;
    out.reason = "obsolete_closing_query_generation";
    lifecycle_log("obsolete_closing_query_generation");
    {
      std::lock_guard<std::mutex> lock(mutex_proposal_);
      proposal_outcome_slot_ = out;
      last_processed_proposal_id_ = prop->proposal_id;
      deferred_active_cycles_ = 0;
    }
    RCLCPP_WARN(
      this->get_logger(),
      "Authoritative reject proposal %llu obsolete cq_gen=%llu current=%llu",
      static_cast<unsigned long long>(prop->proposal_id),
      static_cast<unsigned long long>(prop->closing_query_generation),
      static_cast<unsigned long long>(closing_query_generation_.load()));
    return;
  }
  GLOBAL_MAP auth;
  auto cfg = gmap_authoritative_loop::config_from_par(PAR);
  cfg.route = route;
  cfg.consolidation_stage_check = stage_check;
  uint64_t seed_sequence = 0;
  {
    const uint64_t tw0 = gmap_m7_runtime_diag::now_ns();
    uint64_t tw1 = tw0;
    uint64_t tc1 = tw0;
    std::size_t n_obs = 0;
    {
      std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
      tw1 = gmap_m7_runtime_diag::now_ns();
      gmap.Extract_detection_snapshot(auth);
      seed_sequence = auth_map_seq_;
      if (shadow || gmap.Adaptive_progress()) {
        cfg.shadow_parameters = &PAR;
        cfg.shadow_map_sequence = auth_map_seq_;
        cfg.shadow_map_lifetime = map_lifetime_;
        cfg.shadow_correction_epoch = correction_epoch_;
        cfg.adaptive_progress = gmap.Adaptive_progress();
      }
      tc1 = gmap_m7_runtime_diag::now_ns();
      for (const auto & kf : auth.KeyFDATA) {
        n_obs += kf.Matched_landmark_ids.size();
      }
    }
    gmap_m7_runtime_diag::log_extract(
      "proposal_seed", tw1 - tw0, tc1 - tw1, auth.KeyFDATA.size(),
      auth.AnchorsDATA.size(), n_obs, auth_map_seq_, map_lifetime_);
  }
  gmap_m7_runtime_diag::log_identity_snapshot(
    "proposal_consume_start", prop->proposal_id, prop->closing_keyframe_id,
    map_lifetime_, correction_epoch_, auth);

  std::vector<KEYFRAME> kf_buffer_snapshot;
  {
    std::lock_guard<std::mutex> lock_kf(mutex_rx_kf);
    kf_buffer_snapshot = Kf_buffer;
  }

  const bool suspend =
    (gmap.Sync_admit_mode() == gmap_visual_sync::AdmitMode::Suspend);
  int cycles = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    cycles = deferred_active_cycles_;
  }

  const auto endpoint = gmap_deferred_proposal::evaluate_closing_endpoint(
    prop->closing_keyframe_id,
    prop->map_lifetime,
    map_lifetime_,
    auth,
    kf_buffer_snapshot,
    gmap.Sync_admit_mode(),
    gmap.Sync_boundary_keyframe_id(),
    cycles,
    suspend);

  {
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    deferred_active_cycles_ = endpoint.active_cycles_after;
  }

  if (endpoint.action == gmap_deferred_proposal::DeferDecision::Action::Reject) {
    gmap_loop::ProposalOutcome out;
    out.proposal_id = prop->proposal_id;
    out.state = consolidate ? gmap_loop::ProposalState::ConsolidationRejectedObsolete :
      gmap_loop::ProposalState::Rejected;
    out.reason = endpoint.reason;
    lifecycle_log(endpoint.reason.c_str());
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    proposal_outcome_slot_ = out;
    last_processed_proposal_id_ = prop->proposal_id;
    deferred_proposal_.reset();
    deferred_active_cycles_ = 0;
    RCLCPP_WARN(
      this->get_logger(),
      "Loop proposal %llu rejected (%s) closing_kf=%llu",
      static_cast<unsigned long long>(prop->proposal_id),
      endpoint.reason.c_str(),
      static_cast<unsigned long long>(prop->closing_keyframe_id));
    return;
  }

  if (endpoint.action == gmap_deferred_proposal::DeferDecision::Action::Defer) {
    lifecycle_log(endpoint.reason.c_str());
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    deferred_proposal_ = std::move(*prop);
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Loop proposal %llu deferred (%s) closing_kf=%llu cycles=%d",
      static_cast<unsigned long long>(deferred_proposal_->proposal_id),
      endpoint.reason.c_str(),
      static_cast<unsigned long long>(deferred_proposal_->closing_keyframe_id),
      deferred_active_cycles_);
    return;
  }

  // Admitted — clear defer counter before correction.
  {
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    deferred_active_cycles_ = 0;
  }

  CAM cam;
  cam.distortions = &PAR.Mono_cam_distortions[0];
  cam.cc[0] = PAR.Mono_cam_cc_u;
  cam.cc[1] = PAR.Mono_cam_cc_v;
  cam.fc[0] = PAR.Mono_cam_fc_u;
  cam.fc[1] = PAR.Mono_cam_fc_v;
  cam.alpha_c = PAR.Mono_cam_alpha_c;

  if (consolidate) {
    using gmap_loop::ProposalState;
    const auto start = std::chrono::steady_clock::now();
    gmap_authoritative_loop::CorrectionResult staged;
    try {
      staged = gmap_authoritative_loop::process_proposal_on_workspace(auth, *prop, cam, cfg);
    } catch (const std::exception & error) {
      staged.state = ProposalState::ConsolidationFailed;
      staged.reason = "observation_staging_exception";
      RCLCPP_WARN(this->get_logger(), "Consolidation staging failed: %s", error.what());
    }

    std::optional<uint64_t> committed_sequence;
    double commit_ms = 0;
    if (staged.state == ProposalState::ConsolidationStaged) {
      const auto commit_start = std::chrono::steady_clock::now();
      std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
      std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
      const bool current = run_ctrl_.results_belong_to_generation(step_gen) &&
        run_ctrl_.sources.processing_enabled && active_ref_.valid &&
        slam_identity::equal(prop->closing_kf.session_id, active_ref_.session_id) &&
        prop->closing_kf.epoch_id == active_ref_.epoch_id &&
        prop->map_lifetime == map_lifetime_ &&
        prop->closing_query_generation == closing_query_generation_.load() &&
        seed_sequence == auth_map_seq_;
      if (current) {
        gmap.Commit_consolidated_observations(*staged.workspace, staged.consolidation.closing_slot);
        committed_sequence = ++auth_map_seq_;
        staged.state = ProposalState::ConsolidationCommitted;
        staged.reason = "verified_observations_committed";
      } else {
        staged.state = ProposalState::ConsolidationRejectedObsolete;
        staged.reason = "authoritative_seed_obsolete";
      }
      commit_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - commit_start).count();
    }

    {
      std::lock_guard<std::mutex> lock(mutex_proposal_);
      gmap_loop::ProposalOutcome outcome;
      outcome.proposal_id = prop->proposal_id;
      outcome.state = staged.state;
      outcome.reason = staged.reason;
      outcome.delta_L.zeros();
      outcome.p_G_final_closing.zeros();
      proposal_outcome_slot_ = std::move(outcome);
      last_processed_proposal_id_ = prop->proposal_id;
    }
    if (committed_sequence && gmap.Adaptive_progress()) {
      try {
        auto & progress = *gmap.Adaptive_progress();
        const auto slot = staged.consolidation.closing_slot;
        const auto & committed_ids = gmap.Authoritative_map().KeyFDATA[slot].Matched_landmark_ids;
        const auto start = auth.KeyFDATA[slot].Matched_landmark_ids.size();
        progress.remember(progress.consolidated, prop->proposal_id, prop->closing_keyframe_id,
          prop->matched_historical_keyframe_id,
          std::vector<LandmarkId>(committed_ids.begin() + start, committed_ids.end()));
      } catch (...) {
        RCLCPP_WARN(get_logger(), "Adaptive shadow consolidation history unavailable");
      }
    }
    const auto & stats = staged.consolidation;
    if (shadow) {
      gmap_revisit_shadow::log("consolidation_outcome", [&](auto & record) {
        gmap_revisit_shadow::provenance(record, *prop);
        record.put("route", "consolidate_only");
        record.put("revalidation", gmap_loop::revalidation_name(staged.reval));
        record.put("state", gmap_loop::state_name(staged.state));
        record.put("reason", staged.reason);
        record.put("authoritative_map_sequence", seed_sequence);
        record.put("committed_content_sequence", committed_sequence);
        record.put("proposed", stats.proposed);
        record.put("candidates", stats.candidates);
        record.put("staged_insertions", stats.inserted);
        record.put("committed_insertions", committed_sequence ? stats.inserted : 0);
        record.put("rejected_geometry", stats.rejected_geometry);
        record.put("already_present", stats.already_present);
        record.put("conflict_uv", stats.conflict_uv);
        record.put("cross_identity", stats.cross_identity);
        record.put("cross_identity_sample", stats.conflict_candidates);
        record.put("invalid_identity", stats.invalid_identity);
        record.put("invalid_observation", stats.invalid_observation);
        record.put("excluded_by_repnp", stats.excluded_by_repnp);
        record.put("missing_before_revalidation", stats.missing_before_revalidation);
        record.put("direct_before", stats.direct_before);
        record.put("direct_staged", stats.direct_after);
        record.put("workspace_ms", stats.workspace_ms);
        record.put("candidate_ms", stats.candidates_ms);
        record.put("rebuild_ms", stats.rebuild_ms);
        record.put("commit_ms", commit_ms);
        record.put("duration_ms", std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - start).count());
      });
    }
    RCLCPP_INFO(
      this->get_logger(), "Consolidation proposal=%llu %s staged=%zu committed=%zu reason=%s",
      static_cast<unsigned long long>(prop->proposal_id), gmap_loop::state_name(staged.state),
      stats.inserted, committed_sequence ? stats.inserted : 0, staged.reason.c_str());
    return;
  }

  auto corr = gmap_authoritative_loop::process_proposal_on_workspace(
    auth, *prop, cam, cfg);

  gmap_loop::ProposalOutcome outcome;
  outcome.proposal_id = prop->proposal_id;
  outcome.state = corr.state;
  outcome.reason = corr.reason;
  outcome.delta_L = corr.delta_L;
  outcome.p_G_final_closing = corr.p_G_final_closing;
  outcome.match_ba_refine_ran = corr.match_ba_refine_ran;

  const auto log_adaptive_outcome = [&](uint64_t correction_id) {
      if (!corr.adaptive_decision) { return; }
      gmap_revisit_shadow::log("adaptive_outcome", [&](auto & record) {
        gmap_revisit_shadow::provenance(record, *prop);
        record.put("recommendation", gmap_adaptive_shadow::name(corr.adaptive_decision->category));
        record.put("actual_route", "graph");
        record.put("state", gmap_loop::state_name(outcome.state));
        record.put("post_loop_refine", outcome.match_ba_refine_ran);
        record.put("seed_sequence", seed_sequence);
        record.put("total_evaluation_and_sink_us", corr.adaptive_total_us);
        record.put("output_us", corr.adaptive_output_us);
        record.put("correction_id", correction_id ? std::optional<uint64_t>{correction_id} : std::nullopt);
      }, true);
    };

  if (!corr.committed || !corr.workspace.has_value()) {
    log_adaptive_outcome(0);
    if (corr.state == gmap_loop::ProposalState::DeferredPendingEndpoint) {
      std::lock_guard<std::mutex> lock(mutex_proposal_);
      deferred_proposal_ = std::move(*prop);
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    proposal_outcome_slot_ = outcome;
    last_processed_proposal_id_ = prop->proposal_id;
    RCLCPP_WARN(
      this->get_logger(),
      "Authoritative loop proposal %llu %s (%s)",
      static_cast<unsigned long long>(prop->proposal_id),
      gmap_loop::state_name(corr.state),
      corr.reason.c_str());
    return;
  }

  // Commit under exclusive GMAP ownership (no CLOOP writeback).
  bool send_correction = false;
  bool notify_control_on_apply = false;
  bool publish_std = false;
  bool publish_committed_event = false;
  uint64_t map_revision = 0;
  arma::vec::fixed<3> delta_pos = corr.delta_L;
  CorrectionProvenance send_prov;
  send_prov.session_id = prop->closing_kf.session_id;
  send_prov.epoch_id = prop->closing_kf.epoch_id;
  send_prov.keyframe_id = prop->closing_keyframe_id;
  send_prov.source = (prop->kind == gmap_loop::Kind::Visual)
    ? g6d::CorrectionSource::VisualLoop
    : g6d::CorrectionSource::TagLoop;

  const bool measure_commit = shadow && gmap_revisit_shadow::calibration_enabled();
  const auto commit_start = measure_commit ? std::chrono::steady_clock::now() :
    std::chrono::steady_clock::time_point{};
  {
    std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
    std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
    const bool commit_ok = run_ctrl_.results_belong_to_generation(step_gen) &&
      run_ctrl_.sources.processing_enabled &&
      active_ref_.valid &&
      slam_identity::equal(prop->closing_kf.session_id, active_ref_.session_id) &&
      prop->closing_kf.epoch_id == active_ref_.epoch_id &&
      (prop->kind != gmap_loop::Kind::Visual ||
      (prop->closing_query_generation == closing_query_generation_.load() &&
      prop->map_lifetime == map_lifetime_));
    if (!commit_ok) {
      outcome.state = gmap_loop::ProposalState::Rejected;
      outcome.reason = "generation_or_ref_mismatch";
    } else {
    gmap.Set_GlobalMap(*corr.workspace);
    ++auth_map_seq_;
    ++run_ctrl_.sources.map_revision;
    map_revision = run_ctrl_.sources.map_revision;
    ++correction_epoch_;
    publish_std = true;
    publish_committed_event = true;

    if (run_ctrl_.should_emit_for(send_prov.source) && !home_capture_active_) {
      const uint32_t seq = next_correction_seq_++;
      send_prov.correction_id =
        (static_cast<uint64_t>(correction_boot_nonce_) << 32) | seq;
      send_correction = true;
      notify_control_on_apply = run_ctrl_.should_emit_control_for(send_prov.source);
      VisualSyncCmd sus;
      sus.kind = VisualSyncCmdKind::Suspend;
      sus.correction_id = send_prov.correction_id;
      Queue_visual_sync_cmd(sus);
      outcome.state = gmap_loop::ProposalState::LocalSyncPending;
    } else {
      outcome.state = gmap_loop::ProposalState::GlobalCommitted;
    }
    }  // commit_ok
  }
  const double commit_ms = measure_commit ? std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - commit_start).count() : 0.;

  {
    std::lock_guard<std::mutex> lock(mutex_proposal_);
    proposal_outcome_slot_ = outcome;
    last_processed_proposal_id_ = prop->proposal_id;
  }

  log_adaptive_outcome(send_correction ? send_prov.correction_id : 0);
  if (publish_committed_event && prop->kind == gmap_loop::Kind::Visual && gmap.Adaptive_progress()) {
    try {
      auto & progress = *gmap.Adaptive_progress();
      progress.remember(progress.graph, prop->proposal_id, prop->closing_keyframe_id,
        prop->matched_historical_keyframe_id);
    } catch (...) {
      RCLCPP_WARN(get_logger(), "Adaptive shadow graph history unavailable");
    }
  }
  if (shadow) {
    gmap_revisit_shadow::log("commit_outcome", [&](auto & record) {
      gmap_revisit_shadow::provenance(record, *prop);
      record.put("revalidation", gmap_loop::revalidation_name(corr.reval));
      record.put("authoritative_map_sequence", cfg.shadow_map_sequence);
      record.put("state", gmap_loop::state_name(outcome.state));
      record.put("reason", outcome.reason);
      record.put("committed_map_revision", publish_committed_event ?
        std::optional<uint64_t>{map_revision} : std::nullopt);
      record.put("correction_id", send_correction ?
        std::optional<uint64_t>{send_prov.correction_id} : std::nullopt);
      if (measure_commit) { record.put("commit_ms", commit_ms); }
    });
  }

  if (outcome.state == gmap_loop::ProposalState::Rejected &&
    outcome.reason == "generation_or_ref_mismatch")
  {
    return;
  }

  // Serialize identity evidence outside mutex_get_gm (workspace already owned).
  if (publish_committed_event && corr.workspace.has_value()) {
    gmap_m7_runtime_diag::log_identity_snapshot(
      "authoritative_commit", prop->proposal_id, prop->closing_keyframe_id,
      map_lifetime_, correction_epoch_, *corr.workspace);
    gmap_m7_runtime_diag::log_event(
      "authoritative_commit", prop->proposal_id,
      prop->closing_keyframe_id, map_revision,
      corr.reason.empty() ? gmap_loop::revalidation_name(corr.reval) : corr.reason);
  }

  if (publish_committed_event) {
    Publish_global_loop_committed(
      send_prov, map_revision, prop->source_label, corr.p_G_final_closing,
      corr.match_ba_refine_ran);
  }
  if (publish_std) {
    Publish_standard_viz(step_gen);
  }
  if (send_correction) {
    Send_local_slam_pos_update(
      delta_pos, send_prov.source, send_prov, step_gen, notify_control_on_apply);
  }

  RCLCPP_INFO(
    this->get_logger(),
    "Authoritative loop committed proposal=%llu reval=%s closing=%llu "
    "delta_L=[%.4f %.4f] ba_refine=%d",
    static_cast<unsigned long long>(prop->proposal_id),
    gmap_loop::revalidation_name(corr.reval),
    static_cast<unsigned long long>(prop->closing_keyframe_id),
    corr.delta_L[0], corr.delta_L[1],
    corr.match_ba_refine_ran ? 1 : 0);
}

void Gslam::Update_ordinary_gmap(GMAP & gmap)
{
  if (!consensus_acquisition_) {
    gmap.Update();
    return;
  }
  gmap.Update([this](const KEYFRAME & frame) {
    try { consensus_acquisition_->remember_original(frame); }
    catch (...) { consensus_acquisition_->loss(); }
  });
}

void Gslam::Offer_admitted_visual_queries(GMAP & gmap)
{
  const auto admitted_ids = gmap.Take_newly_admitted_keyframe_ids();
  const uint64_t life = map_lifetime_;
  const uint64_t cq_gen = closing_query_generation_.load();
  const GLOBAL_MAP & am = gmap.Authoritative_map();
  for (uint64_t kid : admitted_ids) {
    if (!experimental_revisit_) {
      std::lock_guard<std::mutex> lock(mutex_cloop_processed_);
      if (cloop_processed_closing_ids_.count(kid) != 0) {
        continue;
      }
    }
    gmap_admitted_cloop::Eligibility e;
    e.keyframe_id = kid;
    e.map_lifetime = life;
    e.closing_query_generation = cq_gen;
    for (const auto & kf : am.KeyFDATA) {
      if (kf.keyframe_id == kid) {
        if (kf.local_original_valid) {
          e.p_L_original = kf.t_c2n_local_original;
          e.p_L_original_valid = true;
        }
        break;
      }
    }
    if (experimental_revisit_) {
      Offer_revisit_query(am, e);
    } else if (admitted_cloop_q_.push(e)) {
      gmap_m7_runtime_diag::log_funnel(
        "eligible_push", kid, life, cq_gen,
        "admitted_map_kf");
    }
  }
}

void Gslam::GMAP_LOOP()
{
  GMAP gmap(PAR);
  {
    std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
    auth_gmap_ = &gmap;
  }
  cout << "-> Global map thread running... " << endl;
  int c_kf = 0;

  while (workers_run_) {
    uint64_t step_gen = 0;
    bool processing = false;
    {
      std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
      if (run_ctrl_.consume_reinit_gmap()) {
        std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
        gmap.InitGmap();
        ++auth_map_seq_;
        c_kf = 0;
        // map_lifetime_ / proposal invalidation already applied in reset path.
      }
      step_gen = run_ctrl_.reset_generation;
      processing = run_ctrl_.sources.processing_enabled;
    }

    // LC-CONSISTENCY-A3: apply sync gate/rebase before draining new KFs.
    {
      std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
      Drain_visual_sync_cmd(gmap);
    }

    // M7.4: process proposals after sync drain, before ordinary Update batch.
    // No CLOOP→GMAP full-map writeback.
    loop_closed_flag = false;
    Process_authoritative_proposals(gmap, step_gen);

    bool new_kf = false;
    CorrectionProvenance step_prov;
    std::vector<KEYFRAME> kf_batch;
    if (processing) {
      std::lock_guard<std::mutex> lock_kf(mutex_rx_kf);
      if (!Kf_buffer.empty()) {
        kf_batch.swap(Kf_buffer);
        new_kf = true;
      }
    }

    if (new_kf) {
      {
        std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
        for (size_t i = 0; i < kf_batch.size(); i++) {
          gmap.Add_Kf(kf_batch[i]);
          // Provenance from the last KF in this batch (originating computation).
          step_prov.session_id = kf_batch[i].session_id;
          step_prov.epoch_id = kf_batch[i].epoch_id;
          step_prov.keyframe_id = kf_batch[i].keyframe_id;
        }
        Update_ordinary_gmap(gmap);
        ++auth_map_seq_;
        Offer_admitted_visual_queries(gmap);
      }

      if (auto * progress = gmap.Adaptive_progress()) {
        for (const auto & entry : progress->consolidated) {
          if (entry.last_ba <= progress->last_reported_ba) { continue; }
          gmap_revisit_shadow::log("adaptive_executed_ba", [&](auto & record) {
            record.put("proposal", entry.proposal);
            record.put("closing", entry.closing);
            record.put("historical", entry.historical);
            record.put("ba_sequence", entry.last_ba);
            record.put("writeback_accepted", entry.last_accepted);
            record.put("cumulative_executed_observations", entry.executed.size());
            record.put("cumulative_accepted_observations", entry.accepted.size());
            record.put("tracking_truncated", entry.truncated);
            record.put("bookkeeping_us", progress->ba_bookkeeping_us);
          }, true);
        }
        progress->last_reported_ba = progress->ba_sequence;
      }

      // Validate generation+enable and commit shared state under one critical
      // section. Capture any outbound correction decision here; send outside
      // locks (async; already-dispatched requests cannot be recalled).
      // Stamp provenance from the KF that originated this step — never the
      // live EstimatorReference at send time.
      bool send_ba = false;
      bool publish_std = false;
      bool publish_legacy = false;
      GLOBAL_MAP legacy_pub_map;
      arma::vec::fixed<3> delta_pos;
      CorrectionProvenance send_prov = step_prov;
      send_prov.source = g6d::CorrectionSource::Ba;
      {
        std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
        std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
        const bool commit = run_ctrl_.results_belong_to_generation(step_gen) &&
          run_ctrl_.sources.processing_enabled &&
          active_ref_.valid &&
          slam_identity::equal(step_prov.session_id, active_ref_.session_id) &&
          step_prov.epoch_id == active_ref_.epoch_id;
        if (commit) {
          const bool skip_for_cl = loop_closed_flag;
          if (!skip_for_cl) {
            if (c_kf % 4 == 0) {
              legacy_pub_map = gmap_map_clone::deep_clone(gmap.Authoritative_map());
              publish_legacy = true;
            }
            publish_std = true;
            if (run_ctrl_.should_emit_for(g6d::CorrectionSource::Ba) &&
              !home_capture_active_)
            {
              delta_pos = gmap.Get_delta_pos();
              const uint32_t seq = next_correction_seq_++;
              send_prov.correction_id =
                (static_cast<uint64_t>(correction_boot_nonce_) << 32) | seq;
              send_ba = true;
            } else if (home_capture_active_ &&
              run_ctrl_.should_emit_for(g6d::CorrectionSource::Ba))
            {
              RCLCPP_INFO_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "Withholding BA correction while home-tag capture is active");
            }
          }
          c_kf++;
        }
      }
      if (publish_legacy) {
        Publish_gmap_data_from(legacy_pub_map);
      }
      // Serialize/publish standard Path+cloud outside worker locks.
      if (publish_std) {
        Publish_standard_viz(step_gen);
      }
      if (send_ba) {
        Send_local_slam_pos_update(
          delta_pos, g6d::CorrectionSource::Ba, send_prov, step_gen, false);
      }
    }

    {
      std::lock_guard<std::mutex> lock_log(mutex_log_gmap);
      if (gmap_get_log_flag) {
        gmap_get_log_flag = false;
        log_data_g(gmap.store);
      }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  {
    std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
    auth_gmap_ = nullptr;
  }
}

void Gslam::CLOOP_LOOP()
{
  CLOOP cloop(PAR);
  cout << "-> Close-loop thread running... " << endl;

  while (workers_run_) {
    uint64_t step_gen = 0;
    bool processing = false;
    uint64_t life = 0;
    uint64_t epoch = 0;
    {
      std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
      if (run_ctrl_.consume_reinit_cloop()) {
        cloop.CLOOP_init();
        cloop.Set_map_lifetime_and_epoch(map_lifetime_, correction_epoch_);
        cloop_last_extract_seq_ = 0;
      }
      step_gen = run_ctrl_.reset_generation;
      processing = run_ctrl_.sources.processing_enabled;
      life = map_lifetime_;
      epoch = correction_epoch_;
    }
    (void)step_gen;

    // Tag / home-tag path may still use CLOSE_LOOP snapshots.
    bool have_cl_kf = false;
    KEYFRAME kf_cl;
    if (processing) {
      std::lock_guard<std::mutex> lock_cl(mutex_rx_kf_cl);
      if (new_kf_cl) {
        new_kf_cl = false;
        kf_cl = kf_cl_last;
        have_cl_kf = true;
      }
    }

    // M7.7.2: visual LC consumes admitted-KF eligibility (not CLOSE_LOOP stream).
    bool have_admitted_visual = false;
    bool run_revisit = false;
    KEYFRAME kf_admitted_visual;
    gmap_admitted_cloop::Eligibility elig{};
    if (processing) {
      bool run_vis_gate = false;
      {
        std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
        run_vis_gate = run_ctrl_.sources.should_run_visual_loop();
      }
      if (run_vis_gate) {
        if (experimental_revisit_) {
          run_revisit = true;
        } else {
          auto e = Pop_visual_query(life);
          if (e.has_value()) {
            elig = *e;
            have_admitted_visual = true;
          }
        }
      }
    }

    // Safety net: correction applied while capture active → fail the window.
    {
      std::lock_guard<std::mutex> lock_rh(mutex_rechome);
      if (home_capture_invalidate_) {
        home_capture_invalidate_ = false;
        cloop.Invalidate_home_tag_capture("correction_during_capture");
        home_capture_active_ = false;
        home_capture_finalize_pending_ = false;
        home_capture_finalize_done_ = true;
        home_capture_finalize_result_ = false;
      }
    }

    // RecHome begin: start capture from original LS KF snapshots.
    {
      std::lock_guard<std::mutex> lock_rh(mutex_rechome);
      if (rechome_begin_flag_) {
        slam_identity::UuidBytes sid;
        uint64_t epoch = 0;
        bool ok = false;
        {
          std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
          ok = active_ref_.valid;
          sid = active_ref_.session_id;
          epoch = active_ref_.epoch_id;
        }
        std::string reason;
        if (ok && cloop.Begin_home_tag_capture(sid, epoch, reason)) {
          home_capture_active_ = true;
          home_capture_finalize_done_ = false;
          home_capture_finalize_result_ = false;
        } else if (ok) {
          RCLCPP_WARN(
            this->get_logger(),
            "RecHome begin refused: %s", reason.c_str());
          // Already ready: keep frozen reference; do not restart silently.
          home_capture_active_ = false;
          {
            std::lock_guard<std::mutex> lock_q(mutex_home_capture_q_);
            home_capture_kf_q_.clear();
          }
        } else {
          RCLCPP_WARN(
            this->get_logger(),
            "RecHome begin ignored: no valid EstimatorReference");
        }
        rechome_begin_flag_ = false;
      }
    }

    // RecHome end: request finalize (cutoff = max KF id/time already seen).
    {
      std::lock_guard<std::mutex> lock_rh(mutex_rechome);
      if (rechome_flag) {
        slam_identity::UuidBytes sid;
        uint64_t epoch = 0;
        bool ok = false;
        {
          std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
          ok = active_ref_.valid;
          sid = active_ref_.session_id;
          epoch = active_ref_.epoch_id;
        }
        if (ok) {
          cloop.Set_n_kf_rechome(sid, epoch);
          if (cloop.Home_tag_capture_is_recording()) {
            cloop.Request_home_tag_capture_finalize();
            home_capture_finalize_pending_ = true;
            home_capture_finalize_idle_iters_ = 0;
            home_capture_finalize_wait_iters_ = 0;
          } else if (cloop.Home_tag_spatial_ready()) {
            home_capture_finalize_result_ = true;
            home_capture_finalize_done_ = true;
            home_capture_active_ = false;
          } else {
            home_capture_finalize_result_ = false;
            home_capture_finalize_done_ = true;
            home_capture_active_ = false;
            RCLCPP_WARN(
              this->get_logger(),
              "RecHome finalize: not recording and no ready reference");
          }
        } else {
          RCLCPP_WARN(
            this->get_logger(),
            "RecHome finalize ignored: no valid EstimatorReference");
        }
        rechome_flag = false;
      }
    }

    // Drain capture queue AFTER finalize request so in-flight KFs ≤ cutoff apply.
    // Observations use admitted KEYFRAME poses (LS selection), never Gmap.KeyFDATA.
    {
      std::vector<KEYFRAME> batch;
      {
        std::lock_guard<std::mutex> lock_q(mutex_home_capture_q_);
        batch.swap(home_capture_kf_q_);
      }
      for (const auto & kf : batch) {
        cloop.Offer_home_tag_capture_kf(kf);
      }
      if (home_capture_finalize_pending_ &&
        cloop.Home_tag_capture_is_recording() &&
        !home_capture_finalize_done_)
      {
        ++home_capture_finalize_wait_iters_;
        // Finalize when the capture queue stayed empty for two consecutive
        // drains (queued pre-cutoff KFs consumed), or after ~1 s bound.
        if (batch.empty()) {
          ++home_capture_finalize_idle_iters_;
        } else {
          home_capture_finalize_idle_iters_ = 0;
        }
        if (home_capture_finalize_idle_iters_ >= 2 ||
          home_capture_finalize_wait_iters_ >= 20)
        {
          const bool ready_now = cloop.Try_finalize_home_tag_capture();
          home_capture_finalize_result_ = ready_now;
          home_capture_finalize_done_ = true;
          home_capture_finalize_pending_ = false;
          home_capture_active_ = false;
        }
      }
    }

    auto run_detection_step = [&](KEYFRAME & kf_query,
        const gmap_admitted_cloop::Eligibility * visual) {
      {
        std::lock_guard<std::mutex> lock_ac(mutex_activate_CL);
        if (activate_CL_flag) {
          activate_CL_flag = false;
          cloop.Set_Activate_Deactivate_CL(true);
        }
      }
      if (!Install_detection_for_query(cloop, life, epoch, visual)) {
        return;
      }
      if (visual) {
        cloop.Step(kf_query);
      } else {
        cloop.Step2(kf_query);
      }
      Publish_detection_result(cloop);
    };

    if (have_admitted_visual) {
      gmap_m7_runtime_diag::log_funnel(
        "eligible_consume", elig.keyframe_id, elig.map_lifetime,
        elig.closing_query_generation, "visual_query");
      // Resolve query KF from a fresh extract inside the lambda; seed identity.
      kf_admitted_visual.keyframe_id = elig.keyframe_id;
      if (elig.p_L_original_valid) {
        kf_admitted_visual.t_c2n_local_original = elig.p_L_original;
        kf_admitted_visual.local_original_valid = true;
      }
      run_detection_step(kf_admitted_visual, &elig);
      gmap_m7_runtime_diag::log_funnel(
        "after_step", elig.keyframe_id, cloop.Diag_pnp_attempts(),
        cloop.Diag_verified_proposals(), "pnp_attempts_cum,verified_cum");
    }

    if (run_revisit) {
      Run_revisit_turn(cloop);
    }
    if (experimental_revisit_) {
      Flush_revisit_events();
    }

    // Tag loop: CLOSE_LOOP stream only (not authoritative visual queries).
    if (have_cl_kf) {
      bool run_tag = false;
      {
        std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
        run_tag = run_ctrl_.sources.should_run_tag_loop();
      }
      if (run_tag) {
        run_detection_step(kf_cl, nullptr);
      }
    }

    // Always deliver outcomes (e.g. after GMAP processed a deferred proposal).
    Deliver_proposal_outcomes(cloop);
    if (consensus_shadow_) {
      Flush_consensus_shadow();
      if (consensus_operational_) { Try_submit_operational_consensus(cloop); }
    }

    {
      std::lock_guard<std::mutex> lock_log(mutex_log_cloop);
      if (cloop_get_log_flag) {
        cloop_get_log_flag = false;
        log_data_c(cloop.store);
      }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}

void Gslam::CorrectionApplied_callback(const interfaces::msg::CorrectionApplied & msg)
{
  // Primary policy: withhold corrections while recording. Safety net if one
  // still applies: invalidate the active capture window (not a Ready freeze).
  if (msg.applied && home_capture_active_) {
    std::lock_guard<std::mutex> lock_rh(mutex_rechome);
    home_capture_invalidate_ = true;
  }
  // Evidence only — completion requires CorrectionFeedbackAccepted (G6b.1).
  RCLCPP_INFO(
    this->get_logger(),
    "[G6b-TXN] saw CorrectionApplied correction_id=%llu snapshot_seq=%llu "
    "applied=%d (awaiting Control feedback acceptance)",
    static_cast<unsigned long long>(msg.correction_id),
    static_cast<unsigned long long>(msg.snapshot_seq),
    msg.applied ? 1 : 0);
}

void Gslam::Cancel_feedback_timeout_timer()
{
  if (feedback_timeout_timer_) {
    feedback_timeout_timer_->cancel();
    feedback_timeout_timer_.reset();
  }
}

void Gslam::Arm_feedback_timeout_timer(uint64_t correction_id)
{
  Cancel_feedback_timeout_timer();
  const int ms = coordinate_feedback_barrier_timeout_ms_;
  feedback_timeout_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(ms),
    [this, correction_id]() {
      CorrectionProvenance prov;
      std::string type;
      uint64_t gen = 0;
      g6b_fb::TxnPhase phase = g6b_fb::TxnPhase::Idle;
      {
        std::lock_guard<std::mutex> lock(mutex_corr_barrier_);
        Cancel_feedback_timeout_timer();
        if (pending_corr_txn_.correction_id != correction_id ||
          pending_corr_txn_.phase != g6b_fb::TxnPhase::AwaitingFeedback)
        {
          return;
        }
        g6b_fb::on_feedback_timeout(pending_corr_txn_);
        phase = pending_corr_txn_.phase;
        prov = pending_corr_provenance_;
        type = pending_corr_txn_.type;
        gen = pending_corr_txn_.dispatch_generation;
        RCLCPP_WARN(
          this->get_logger(),
          "Correction feedback barrier timeout for correction_id=%llu; "
          "holding pause (applied unresolved — no plan resume)",
          static_cast<unsigned long long>(correction_id));
      }
      Complete_coordinated_txn_locked(prov, type, gen, phase);
    });
}

void Gslam::Complete_coordinated_txn_locked(
  const CorrectionProvenance & provenance,
  const std::string & type,
  uint64_t dispatch_generation,
  g6b_fb::TxnPhase phase)
{
  // Caller may hold mutex_corr_barrier_ briefly before calling; we take
  // run_ctrl_ separately. Do not block the executor waiting for topics.
  {
    std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
    if (!run_ctrl_.results_belong_to_generation(dispatch_generation)) {
      Release_or_abort_control(provenance, type, false, true, false);
      std::lock_guard<std::mutex> lock(mutex_corr_barrier_);
      g6b_fb::clear_txn(pending_corr_txn_);
      return;
    }
  }
  if (phase == g6b_fb::TxnPhase::ReadyToRelease) {
    Release_or_abort_control(provenance, type, true, false, true);
    std::lock_guard<std::mutex> lock(mutex_corr_barrier_);
    g6b_fb::clear_txn(pending_corr_txn_);
    Cancel_feedback_timeout_timer();
    RCLCPP_INFO(
      this->get_logger(),
      "[G6b-TXN] coordinated release after feedback correction_id=%llu",
      static_cast<unsigned long long>(provenance.correction_id));
    return;
  }
  if (phase == g6b_fb::TxnPhase::NotApplied) {
    // Definite non-application → abort may restore plan.
    Release_or_abort_control(provenance, type, false, true, true);
    std::lock_guard<std::mutex> lock(mutex_corr_barrier_);
    g6b_fb::clear_txn(pending_corr_txn_);
    Cancel_feedback_timeout_timer();
    return;
  }
  if (phase == g6b_fb::TxnPhase::UnresolvedHold) {
    // Applied (or unknown) without feedback — abort without resume.
    Release_or_abort_control(provenance, type, true, true, false);
    std::lock_guard<std::mutex> lock(mutex_corr_barrier_);
    g6b_fb::clear_txn(pending_corr_txn_);
    Cancel_feedback_timeout_timer();
    return;
  }
}

void Gslam::CorrectionFeedbackAccepted_callback(
  const interfaces::msg::CorrectionFeedbackAccepted & msg)
{
  CorrectionProvenance prov;
  std::string type;
  uint64_t gen = 0;
  bool do_complete = false;
  g6b_fb::TxnPhase phase = g6b_fb::TxnPhase::Idle;
  {
    std::lock_guard<std::mutex> lock(mutex_corr_barrier_);
    const bool ready = g6b_fb::on_feedback_accepted(
      pending_corr_txn_, early_feedback_ids_, msg.correction_id,
      msg.snapshot_seq, msg.feedback_mode);
    RCLCPP_INFO(
      this->get_logger(),
      "[G6b-TXN] CorrectionFeedbackAccepted correction_id=%llu "
      "snapshot_seq=%llu mode=%s phase=%s",
      static_cast<unsigned long long>(msg.correction_id),
      static_cast<unsigned long long>(msg.snapshot_seq),
      msg.feedback_mode.c_str(),
      g6b_fb::phase_name(pending_corr_txn_.phase));
    if (ready) {
      do_complete = true;
      phase = pending_corr_txn_.phase;
      prov = pending_corr_provenance_;
      type = pending_corr_txn_.type;
      gen = pending_corr_txn_.dispatch_generation;
      Cancel_feedback_timeout_timer();
    }
  }
  if (do_complete) {
    Complete_coordinated_txn_locked(prov, type, gen, phase);
  }
}

bool Gslam::Prepare_control_pause(
  const CorrectionProvenance & provenance, const std::string & type)
{
  if (!client_correction_coord_) {
    return false;
  }
  if (!client_correction_coord_->service_is_ready()) {
    return false;
  }
  auto req = std::make_shared<interfaces::srv::CorrectionCoordinate::Request>();
  req->operation = "prepare_pause";
  req->session_id = slam_identity::to_msg(provenance.session_id);
  req->epoch_id = provenance.epoch_id;
  req->transaction_id = provenance.correction_id;
  req->owner_generation = correction_boot_nonce_;
  req->correction_type = type;
  req->signal_close_loop = false;
  req->resume_plan_if_owned = false;
  auto future = client_correction_coord_->async_send_request(req);
  const auto status = future.wait_for(
    std::chrono::milliseconds(coordinate_pause_timeout_ms_));
  if (status != std::future_status::ready) {
    RCLCPP_WARN(this->get_logger(), "CorrectionCoordinate prepare_pause timeout");
    return false;
  }
  auto resp = future.get();
  if (!resp || !resp->success || !resp->cmd_source_quiescent) {
    RCLCPP_WARN(
      this->get_logger(),
      "CorrectionCoordinate prepare_pause failed: success=%d quiescent=%d reason=%s",
      resp ? (resp->success ? 1 : 0) : 0,
      resp ? (resp->cmd_source_quiescent ? 1 : 0) : 0,
      resp ? resp->reason.c_str() : "null");
    return false;
  }
  return true;
}

void Gslam::Release_or_abort_control(
  const CorrectionProvenance & provenance,
  const std::string & type,
  bool applied,
  bool abort,
  bool resume_if_owned)
{
  if (!client_correction_coord_ || !client_correction_coord_->service_is_ready()) {
    return;
  }
  auto req = std::make_shared<interfaces::srv::CorrectionCoordinate::Request>();
  req->operation = abort ? "abort" : "release";
  req->session_id = slam_identity::to_msg(provenance.session_id);
  req->epoch_id = provenance.epoch_id;
  req->transaction_id = provenance.correction_id;
  req->owner_generation = correction_boot_nonce_;
  req->correction_type = type;
  req->signal_close_loop = !abort && applied && (type == "close_loop");
  // release: resume when applied+feedback done. abort: only definite non-apply.
  req->resume_plan_if_owned = resume_if_owned;
  (void)client_correction_coord_->async_send_request(req);
}

void Gslam::Send_local_slam_pos_update(
  arma::vec::fixed<3> & Delta_kf_n,
  g6d::CorrectionSource source,
  const CorrectionProvenance & provenance,
  uint64_t dispatch_generation,
  bool /*notify_control_on_apply*/)
{
  if (!client_local_slam_pos_update_) {
    return;
  }
  const std::string type = g6d::ls_update_type_for(source);
  const std::string source_name = g6d::source_name(source);
  const bool apply_this = run_ctrl_.should_emit_for(source);

  // LC-CONSISTENCY-A4.1: SLAM→Local synchronization is estimator-only.
  // Never CoordPause / quiescence / release / resume / legacy SimpleServ 'c'.
  // Flight-plan execution continues independently (Webots: Slam_feedback=false).
  const auto decision = g6_coord::decide_estimator_only_dispatch(apply_this);
  if (!decision.may_dispatch) {
    RCLCPP_WARN(
      this->get_logger(),
      "Dropping %s/%s correction: %s", type.c_str(), source_name.c_str(),
      decision.reason.c_str());
    VisualSyncCmd op;
    op.kind = VisualSyncCmdKind::Open;
    op.correction_id = provenance.correction_id;
    Queue_visual_sync_cmd(op);
    return;
  }
  if (g6_coord::requires_control_pause(decision)) {
    // Defensive: estimator-only dispatch must never request pause.
    RCLCPP_ERROR(
      this->get_logger(),
      "Internal error: estimator-only dispatch requested control pause "
      "(correction_id=%llu) — dropping",
      static_cast<unsigned long long>(provenance.correction_id));
    VisualSyncCmd op;
    op.kind = VisualSyncCmdKind::Open;
    op.correction_id = provenance.correction_id;
    Queue_visual_sync_cmd(op);
    return;
  }

  // Non-blocking readiness only — never wait under locks. Once
  // async_send_request returns, the request cannot be recalled.
  if (!client_local_slam_pos_update_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "local_slam_pos_update unavailable; dropping %s/%s correction",
      type.c_str(), source_name.c_str());
    VisualSyncCmd op;
    op.kind = VisualSyncCmdKind::Open;
    op.correction_id = provenance.correction_id;
    Queue_visual_sync_cmd(op);
    return;
  }
  auto request = std::make_shared<interfaces::srv::LSposUpdate::Request>();
  request->delta_x = Delta_kf_n[0];
  request->delta_y = Delta_kf_n[1];
  request->delta_z = Delta_kf_n[2];
  request->type = type;
  request->source = source_name;
  request->session_id = slam_identity::to_msg(provenance.session_id);
  request->epoch_id = provenance.epoch_id;
  request->keyframe_id = provenance.keyframe_id;
  request->correction_id = provenance.correction_id;

  RCLCPP_INFO(
    this->get_logger(),
    "SYNC_REQUEST estimator-only LSposUpdate %s/%s correction_id=%llu "
    "(no control pause)",
    type.c_str(), source_name.c_str(),
    static_cast<unsigned long long>(provenance.correction_id));

  using ServiceT = interfaces::srv::LSposUpdate;
  auto callback =
    [this, dispatch_generation, type, source, provenance](
      rclcpp::Client<ServiceT>::SharedFuture future)
    {
      bool applied = false;
      bool unresolved = false;
      bool stale_generation = false;
      const uint64_t cid = provenance.correction_id;
      {
        std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
        if (!run_ctrl_.results_belong_to_generation(dispatch_generation)) {
          RCLCPP_WARN(
            this->get_logger(),
            "Ignoring stale LSposUpdate response after reset "
            "(correction_id=%llu generation=%llu)",
            static_cast<unsigned long long>(cid),
            static_cast<unsigned long long>(dispatch_generation));
          stale_generation = true;
        } else {
          std::shared_ptr<ServiceT::Response> resp;
          try {
            resp = future.get();
          } catch (const std::exception & ex) {
            RCLCPP_WARN(
              this->get_logger(), "LSposUpdate response error: %s", ex.what());
            unresolved = true;
          }
          if (!unresolved) {
            if (!resp) {
              unresolved = true;
            } else {
              RCLCPP_INFO(
                this->get_logger(),
                "LSposUpdate %s/%s correction_id=%llu accepted=%d applied=%d "
                "outcome=%s applied_delta=[%.4f %.4f %.4f] last_gen_kf=%llu",
                type.c_str(),
                g6d::source_name(source),
                static_cast<unsigned long long>(cid),
                resp->accepted ? 1 : 0,
                resp->applied ? 1 : 0,
                resp->outcome.c_str(),
                resp->applied_delta_x, resp->applied_delta_y, resp->applied_delta_z,
                static_cast<unsigned long long>(resp->last_generated_keyframe_id));
              if (resp->outcome == "apply_pending") {
                unresolved = true;
              }
              applied = resp->applied;
              // A3: rebase/boundary only on definitive applied.
              // Unknown keeps Suspend — do not Open or rebase. Control unaffected.
              if (!unresolved) {
                if (applied) {
                  VisualSyncCmd ap;
                  ap.kind = VisualSyncCmdKind::Applied;
                  ap.dx = resp->applied_delta_x;
                  ap.dy = resp->applied_delta_y;
                  ap.watermark = resp->last_generated_keyframe_id;
                  ap.correction_id = cid;
                  Queue_visual_sync_cmd(ap);
                } else {
                  VisualSyncCmd op;
                  op.kind = VisualSyncCmdKind::Open;
                  op.correction_id = cid;
                  Queue_visual_sync_cmd(op);
                }
              } else {
                RCLCPP_ERROR(
                  this->get_logger(),
                  "SYNC unknown apply status correction_id=%llu — "
                  "admit remains suspended (no rebase); control plan continues",
                  static_cast<unsigned long long>(cid));
              }
            }
          }
        }
      }
      if (stale_generation) {
        VisualSyncCmd op;
        op.kind = VisualSyncCmdKind::Open;
        op.correction_id = cid;
        Queue_visual_sync_cmd(op);
        return;
      }
      if (unresolved) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Correction outcome unresolved (correction_id=%llu); "
          "GMAP admit suspended; control plan continues",
          static_cast<unsigned long long>(cid));
        return;
      }
      (void)applied;
    };

  (void)client_local_slam_pos_update_->async_send_request(request, callback);
}

void Gslam::Send_control_loop_closed_signal()
{
  if (!client_control_run_ || !client_control_run_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "control_run_service unavailable; dropping loop-closed signal");
    return;
  }
  auto request = std::make_shared<interfaces::srv::SimpleServ::Request>();
  request->cmd = 'c';
  (void)client_control_run_->async_send_request(request);
}

void Gslam::Publish_global_loop_committed(
  const CorrectionProvenance & provenance,
  uint64_t map_revision,
  const std::string & source,
  const arma::vec::fixed<3> & committed_camera,
  bool match_ba_refine_ran)
{
  if (!pub_global_loop_committed_) {
    return;
  }
  interfaces::msg::GlobalLoopCommitted msg;
  msg.session_id = slam_identity::to_msg(provenance.session_id);
  msg.epoch_id = provenance.epoch_id;
  msg.keyframe_id = provenance.keyframe_id;
  msg.map_revision = map_revision;
  msg.source = source;
  msg.committed_camera_x = committed_camera[0];
  msg.committed_camera_y = committed_camera[1];
  msg.committed_camera_z = committed_camera[2];
  msg.match_ba_refine_ran = match_ba_refine_ran;
  pub_global_loop_committed_->publish(msg);
  RCLCPP_INFO(
    this->get_logger(),
    "GlobalLoopCommitted source=%s map_revision=%llu keyframe_id=%llu "
    "camera=[%.3f %.3f %.3f] match_ba_refine=%d "
    "(informational — does not imply Local/Control feedback)",
    source.c_str(),
    static_cast<unsigned long long>(map_revision),
    static_cast<unsigned long long>(provenance.keyframe_id),
    committed_camera[0], committed_camera[1], committed_camera[2],
    match_ba_refine_ran ? 1 : 0);
}

void Gslam::Publish_gmap_data_from(const GLOBAL_MAP & map)
{
  // Legacy custom Gmap (internal camera poses; no D). Retained during transition.
  // Prefer ~/global_keyframes + ~/global_landmarks for RViz2/Plot2.
  auto message = interfaces::msg::Gmap();

  for (size_t i = 0; i < map.KeyFDATA.size(); i++) {
    arma::mat::fixed<3, 3> Rn2c = map.KeyFDATA[i].Rn2c;
    arma::vec::fixed<3> t_c2n = map.KeyFDATA[i].t_c2n;

    arma::vec::fixed<4> q_n2c;
    Ra2b_TO_Quat_a2b_arma(Rn2c, q_n2c);

    geometry_msgs::msg::Transform t_n2c;
    t_n2c.translation.x = t_c2n(0);
    t_n2c.translation.y = t_c2n(1);
    t_n2c.translation.z = t_c2n(2);
    t_n2c.rotation.w = q_n2c(0);
    t_n2c.rotation.x = q_n2c(1);
    t_n2c.rotation.y = q_n2c(2);
    t_n2c.rotation.z = q_n2c(3);
    message.n2c.push_back(t_n2c);
  }

  int j = PAR.GM_factor_anchors_sent_to_plot;
  if (map.AnchorsDATA.size() > 100) {
    j = 10;
  }
  if (j < 1) {
    j = 1;
  }

  for (size_t i = 0; i < map.AnchorsDATA.size(); i = i + static_cast<size_t>(j)) {
    geometry_msgs::msg::Point p;
    p.x = map.AnchorsDATA[i].AnchorState[0];
    p.y = map.AnchorsDATA[i].AnchorState[1];
    p.z = map.AnchorsDATA[i].AnchorState[2];
    message.gmap_anchors.push_back(p);
  }

  pub_gmap_data_->publish(message);
}

bool Gslam::Capture_map_snapshot_locked(
  const GLOBAL_MAP & map, g4_viz::MapSnapshot & snap, uint64_t generation)
{
  // Caller holds mutex_run_ctrl_ + mutex_get_gm.
  if (!run_ctrl_.results_belong_to_generation(generation)) {
    return false;
  }
  snap = g4_viz::MapSnapshot{};
  snap.generation = generation;
  snap.epoch_id = active_ref_.epoch_id;
  snap.keyframes.reserve(map.KeyFDATA.size());
  for (const auto & kf : map.KeyFDATA) {
    g4_viz::SnapshotKeyframe sk;
    // BA/CL revise camera pose (t_c2n, Rn2c) but leave r_N/Rn2r stale.
    // Reconstruct body from the committed camera pose + stored extrinsics:
    //   Rn2c = Rr2c * Rn2r  =>  Rn2r = Rr2c^T * Rn2c
    //   t_c2n = r_N + Rn2r^T * t_c2r  =>  r_N = t_c2n - Rn2r^T * t_c2r
    const arma::mat::fixed<3, 3> Rn2r = kf.Rr2c.t() * kf.Rn2c;
    const arma::vec::fixed<3> r_N = kf.t_c2n - Rn2r.t() * kf.t_c2r;
    sk.r_N[0] = r_N(0);
    sk.r_N[1] = r_N(1);
    sk.r_N[2] = r_N(2);
    for (int c = 0; c < 3; ++c) {
      for (int r = 0; r < 3; ++r) {
        sk.Rn2r_cm[c * 3 + r] = Rn2r(r, c);
      }
    }
    sk.source_stamp_valid = kf.source_stamp_valid;
    if (kf.source_stamp_valid) {
      sk.stamp_sec = static_cast<int32_t>(kf.source_time_ms / 1000L);
      sk.stamp_nanosec =
        static_cast<uint32_t>((kf.source_time_ms % 1000L) * 1000000L);
    }
    sk.keyframe_id = kf.keyframe_id;
    snap.keyframes.push_back(sk);
  }
  snap.landmarks.reserve(map.AnchorsDATA.size());
  for (const auto & a : map.AnchorsDATA) {
    g4_viz::SnapshotLandmark lm;
    lm.x = a.AnchorState(0);
    lm.y = a.AnchorState(1);
    lm.z = a.AnchorState(2);
    snap.landmarks.push_back(lm);
  }
  return true;
}

void Gslam::Publish_standard_viz(uint64_t generation)
{
  g4_viz::MapSnapshot snap;
  {
    std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
    std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
    if (auth_gmap_ == nullptr) {
      return;
    }
    if (!Capture_map_snapshot_locked(
        auth_gmap_->Authoritative_map(), snap, generation))
    {
      return;
    }
  }

  std_msgs::msg::Header header;
  header.frame_id = public_frame_id_;
  header.stamp = this->get_clock()->now();

  const auto path = g4_viz::make_keyframe_path(
    header, snap.keyframes, path_max_poses_);
  const auto cloud = g4_viz::make_landmark_cloud(
    header, snap.landmarks, landmark_cloud_max_points_);

  {
    std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
    // Drop if a reset/new-reference emptied the map after the snapshot.
    if (!run_ctrl_.results_belong_to_generation(generation)) {
      return;
    }
  }

  pub_global_keyframes_->publish(path);
  pub_global_landmarks_->publish(cloud);
}

void Gslam::Publish_empty_standard_viz(uint64_t generation)
{
  std_msgs::msg::Header header;
  header.frame_id = public_frame_id_;
  header.stamp = this->get_clock()->now();
  const auto path = g4_viz::make_empty_path(header);
  const auto cloud = g4_viz::make_empty_cloud(header);

  {
    std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
    // Only latch empty outputs that still belong to this reset generation.
    if (!run_ctrl_.results_belong_to_generation(generation)) {
      return;
    }
  }
  pub_global_keyframes_->publish(path);
  pub_global_landmarks_->publish(cloud);
}

bool Gslam::try_admit_and_convert_kf(
  const interfaces::msg::Kf & msg, KEYFRAME & kf_out, const char * stream_name)
{
  {
    std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
    if (!run_ctrl_.should_accept_keyframe()) {
      return false;
    }
    const auto admit = admit_keyframe(
      active_ref_,
      slam_identity::from_msg(msg.session_id),
      msg.epoch_id,
      msg.keyframe_id,
      msg.stream,
      msg.source_stamp_valid,
      accept_missing_source_stamp_,
      static_cast<int>(msg.img.height),
      static_cast<int>(msg.img.width),
      PAR.Mono_cam_img_rows,
      PAR.Mono_cam_img_cols,
      seen_keyframe_ids_);
    if (!admit.accepted) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Gslam drop %s KF id=%llu: %s",
        stream_name,
        static_cast<unsigned long long>(msg.keyframe_id),
        admit.reason.c_str());
      return false;
    }
  }

  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(msg.img, sensor_msgs::image_encodings::MONO8);

  kf_out.frame = cv_ptr->image;
  arma::vec::fixed<3> t_c2r;
  t_c2r(0) = msg.r2c.translation.x;
  t_c2r(1) = msg.r2c.translation.y;
  t_c2r(2) = msg.r2c.translation.z;
  kf_out.t_c2r = t_c2r;

  double quat[4];
  quat[0] = msg.r2c.rotation.w;
  quat[1] = msg.r2c.rotation.x;
  quat[2] = msg.r2c.rotation.y;
  quat[3] = msg.r2c.rotation.z;
  double Rr2c_a[9];
  quat2R_col_major(quat, Rr2c_a);
  arma::mat Rr2c(Rr2c_a, 3, 3);
  kf_out.Rr2c = Rr2c;

  arma::vec::fixed<3> r_N;
  r_N(0) = msg.n2r.translation.x;
  r_N(1) = msg.n2r.translation.y;
  r_N(2) = msg.n2r.translation.z;
  kf_out.r_N = r_N;

  double quat2[4];
  quat2[0] = msg.n2r.rotation.w;
  quat2[1] = msg.n2r.rotation.x;
  quat2[2] = msg.n2r.rotation.y;
  quat2[3] = msg.n2r.rotation.z;
  double Rn2r_a[9];
  quat2R_col_major(quat2, Rn2r_a);
  arma::mat Rn2r(Rn2r_a, 3, 3);
  kf_out.Rn2r = Rn2r;

  kf_out.Rn2c = Rr2c * Rn2r;
  kf_out.t_c2n = r_N + Rn2r.t() * t_c2r;
  kf_out.radius_uncertainty = msg.radius_uncertainty;

  // Preserve identity captured by Local SLAM at selection time.
  kf_out.session_id = slam_identity::from_msg(msg.session_id);
  kf_out.epoch_id = msg.epoch_id;
  kf_out.keyframe_id = msg.keyframe_id;
  kf_out.stream = msg.stream;
  kf_out.source_stamp_valid = msg.source_stamp_valid;
  if (msg.source_stamp_valid) {
    kf_out.source_time_ms =
      static_cast<long int>(msg.header.stamp.sec) * 1000L +
      static_cast<long int>(msg.header.stamp.nanosec) / 1000000L;
  } else {
    kf_out.source_time_ms = 0;
  }
  return true;
}

void Gslam::EstimatorReference_callback(
  const interfaces::msg::EstimatorReference & msg)
{
  const auto sid = slam_identity::from_msg(msg.session_id);
  RefUpdateAction action = RefUpdateAction::None;
  {
    std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
    action = classify_reference_update(active_ref_, msg.valid, sid, msg.epoch_id);
    if (action == RefUpdateAction::RejectStaleSession) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Gslam ignoring stale/conflict EstimatorReference session=%s",
        slam_identity::to_string(sid).c_str());
      return;
    }
    if (action == RefUpdateAction::None) {
      return;
    }
    apply_reference_update(active_ref_, action, msg.valid, sid, msg.epoch_id);
  }
  // clear_for_reference_change takes mutex_run_ctrl_ — must not hold it here.

  if (action == RefUpdateAction::Invalidate ||
    action == RefUpdateAction::IdentityChange)
  {
    clear_for_reference_change(
      action == RefUpdateAction::Invalidate ?
        "EstimatorReference invalid" :
        "EstimatorReference session/epoch change");
  } else if (action == RefUpdateAction::MetadataOnly) {
    RCLCPP_DEBUG(
      this->get_logger(),
      "Gslam EstimatorReference metadata-only update (same session/epoch)");
  }
}

void Gslam::Kf_cl_callback(const interfaces::msg::Kf & msg)
{
  KEYFRAME kf;
  if (!try_admit_and_convert_kf(msg, kf, "close_loop")) {
    return;
  }
  // Capture uses the admitted LS snapshot (same object), before any Gmap mutation.
  if (home_capture_active_) {
    std::lock_guard<std::mutex> lock_q(mutex_home_capture_q_);
    home_capture_kf_q_.push_back(kf);
  }
  std::lock_guard<std::mutex> lock(mutex_rx_kf_cl);
  kf_cl_last = kf;
  new_kf_cl = true;
}

void Gslam::Kf_callback(const interfaces::msg::Kf & msg)
{
  KEYFRAME kf;
  if (!try_admit_and_convert_kf(msg, kf, "map")) {
    return;
  }
  if (home_capture_active_) {
    std::lock_guard<std::mutex> lock_q(mutex_home_capture_q_);
    home_capture_kf_q_.push_back(kf);
  }
  std::lock_guard<std::mutex> lock(mutex_rx_kf);
  Kf_buffer.push_back(kf);
}

void Gslam::Handle_enable_service(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  {
    // Lock order: run_ctrl → kf → kf_cl → gm
    std::lock_guard<std::mutex> lock_ctrl(mutex_run_ctrl_);
    run_ctrl_.set_processing_enabled(request->data);
    if (!request->data) {
      std::lock_guard<std::mutex> lock_kf(mutex_rx_kf);
      std::lock_guard<std::mutex> lock_cl(mutex_rx_kf_cl);
      std::lock_guard<std::mutex> lock_gm(mutex_get_gm);
      clear_pending_keyframes_locked();
    }
  }
  response->success = true;
  response->message = request->data ?
    "globalslam processing enabled (in-flight steps may still finish; "
    "corrections gated by Apply_global_corrections; already-dispatched "
    "async requests cannot be recalled)" :
    "globalslam processing disabled; pending KF dropped "
    "(does not promise worker quiescence; already-dispatched async "
    "requests cannot be recalled)";
  RCLCPP_INFO(this->get_logger(), "Gslam ~/enable %s", response->message.c_str());
}

void Gslam::Handle_reset_service(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  request_reset();
  response->success = true;
  response->message = "globalslam reset requested";
}

void Gslam::Handle_globalslam_run_service(
  const std::shared_ptr<interfaces::srv::SimpleServ::Request> request,
  std::shared_ptr<interfaces::srv::SimpleServ::Response> response)
{
  if (request->cmd == '0') {
    std::lock_guard<std::mutex> lock_g(mutex_log_gmap);
    gmap_get_log_flag = true;
    std::lock_guard<std::mutex> lock_c(mutex_log_cloop);
    cloop_get_log_flag = true;
  }
  if (request->cmd == 'i') {
    request_reset();
  }
  if (request->cmd == 'b') {
    // Begin RecHome home-tag position capture (before exploration).
    {
      std::lock_guard<std::mutex> lock(mutex_rechome);
      rechome_begin_flag_ = true;
      home_capture_active_ = true;  // enqueue admitted KFs immediately
      home_capture_finalize_done_ = false;
      home_capture_finalize_result_ = false;
      home_capture_finalize_pending_ = false;
      home_capture_invalidate_ = false;
    }
    response->response = true;
  } else if (request->cmd == 'u') {
    // End RecHome: finalize capture + stamp n_kf_home.
    {
      std::lock_guard<std::mutex> lock(mutex_rechome);
      rechome_flag = true;
      home_capture_finalize_done_ = false;
    }
    // Bounded wait for CLOOP worker to finalize (drain + estimate).
    const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
    bool done = false;
    bool ok = false;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(mutex_rechome);
        done = home_capture_finalize_done_;
        ok = home_capture_finalize_result_;
      }
      if (done) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    response->response = done && ok;
    if (!done) {
      RCLCPP_WARN(
        this->get_logger(),
        "RecHome finalize timed out waiting for capture worker");
    } else if (!ok) {
      RCLCPP_WARN(
        this->get_logger(),
        "RecHome finalize completed without a ready home-tag reference");
    }
  } else if (request->cmd == 'c') {
    std::lock_guard<std::mutex> lock(mutex_activate_CL);
    activate_CL_flag = true;
    response->response = true;
  } else {
    response->response = true;
  }
}

void Gslam::log_data_g(STOREG & data)
{
  cout << "----> Global Map stats: <----" << endl;
  cout << "Total number of keyframes: " << data.n_kf << endl;
  cout << "Total number of initialized Anchors: " << data.n_init_anchors << endl;
  cout << "Total number of deleted Anchors: " << data.n_delete_anchors << endl;
  cout << "Map size (number of anchors): " << data.n_init_anchors - data.n_delete_anchors << endl;
  cout << "Total computation time: " << data.total_comp_time << endl;

  double mean_anchors, std_anchors, sum_anchors;
  mean_std(data.n_anchors_per_step.second, mean_anchors, std_anchors, sum_anchors);
  cout << "Mean Anchors per step: " << mean_anchors << "  Std. Anchors per step: " << std_anchors <<
    endl;

  double mean_time, std_time, sum_time;
  mean_std(data.time_per_step.second, mean_time, std_time, sum_time);
  cout << "Mean Computation time per step: " << mean_time <<
    "  Std. Computation time per frame: " << std_time << endl;

  std::ofstream myfile("log_gmap");
  if (myfile.is_open()) {
    myfile << "Total number of keyframes: " << data.n_kf << endl;
    myfile << "Total number of initialized Anchors: " << data.n_init_anchors << endl;
    myfile << "Total number of deleted Anchors: " << data.n_delete_anchors << endl;
    myfile << "Map size (number of anchors): " << data.n_init_anchors - data.n_delete_anchors <<
      endl;
    myfile << "Total computation time: " << data.total_comp_time << endl;
    myfile << "Mean Anchors per step: " << mean_anchors << "  Std. Anchors per step: " <<
      std_anchors << endl;
    myfile << "Mean Computation time per step: " << mean_time <<
      "  Std. Computation time per step: " << std_time << endl;
    myfile.close();
  } else {
    std::cout << "Unable to create or open the file.\n";
  }
  log_data_to_file("log_gmap_anchors_per_step", data.n_anchors_per_step);
  log_data_to_file("log_gmap_time_per_step", data.time_per_step);
  log_data_to_file("log_gmap_kf_per_step", data.n_kf_per_step);
}

void Gslam::log_data_c(STOREC & data)
{
  cout << "----> Closing loop stats: <----" << endl;
  cout << "Total computation time: " << data.total_comp_time << endl;

  double mean_time, std_time, sum_time;
  mean_std(data.time_search_per_step.second, mean_time, std_time, sum_time);
  cout << "Mean Computation time per step: " << mean_time <<
    "  Std. Computation time per step: " << std_time << endl;

  for (size_t i = 0; i < data.cloop_stats.size(); i++) {
    cout << "-- Closing loop stats at step: " << data.cloop_stats[i].step << endl;
    cout << "   Number of intents before CL: " << data.cloop_stats[i].n_loop_closing_intents <<
      endl;
    cout << "   XY Error correction y pose (m): " << data.cloop_stats[i].error_correction << endl;
    cout << "   Mean reprojection error (pixel): " << data.cloop_stats[i].reprojection_error <<
      endl;
    cout << "   Distance traveled (m): " << data.cloop_stats[i].distance_traveled << endl;
  }

  std::ofstream myfile("log_cloop");
  if (myfile.is_open()) {
    myfile << "Total search computation time: " << data.total_comp_time << endl;
    myfile << "Mean Computation search time per step: " << mean_time <<
      "  Std. Computation search time per step: " << std_time << endl;
    for (size_t i = 0; i < data.cloop_stats.size(); i++) {
      myfile << "-- Closing loop stats at step: " << data.cloop_stats[i].step << endl;
      myfile << "   Number of intents before CL: " << data.cloop_stats[i].n_loop_closing_intents <<
        endl;
      myfile << "   XY Error correction y pose (m): " << data.cloop_stats[i].error_correction <<
        endl;
      myfile << "   Mean reprojection error (pixel): " << data.cloop_stats[i].reprojection_error <<
        endl;
      myfile << "   Distance traveled (m): " << data.cloop_stats[i].distance_traveled << endl;
    }
    myfile.close();
  } else {
    std::cout << "Unable to create or open the file.\n";
  }
  log_data_to_file("log_cloop_time_per_step", data.time_search_per_step);
}

void Gslam::log_data_to_file(
  string file_name, std::pair<std::vector<double>, std::vector<double>> & data)
{
  std::ofstream myfile(file_name);
  if (myfile.is_open()) {
    for (size_t i = 0; i < data.first.size(); i++) {
      myfile << data.first[i] << "," << data.second[i] << endl;
    }
    myfile.close();
  } else {
    std::cout << "Unable to create or open the file.\n";
  }
}

void Gslam::mean_std(
  std::vector<double> & data, double & mean, double & std, double & sum)
{
  sum = 0;
  for (size_t i = 0; i < data.size(); i++) {
    sum = sum + data[i];
  }
  mean = data.empty() ? 0.0 : sum / static_cast<double>(data.size());

  double sum_sq = 0;
  for (size_t i = 0; i < data.size(); i++) {
    sum_sq = sum_sq + pow(data[i] - mean, 2);
  }
  std = data.empty() ? 0.0 : sqrt(sum_sq / static_cast<double>(data.size()));
}

}  // namespace globalslam

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(globalslam::Gslam)
