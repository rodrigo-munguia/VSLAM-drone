#include "globalslam_component.hpp"

#include <cmath>
#include <unordered_set>

#include "gmap_landmark_identity.hpp"
#include "gmap_consensus_acquisition.hpp"
#include "gmap_authoritative_loop.hpp"
#include "cloop_consensus_shadow.hpp"
#include "gmap_revisit_shadow_log.hpp"

namespace globalslam
{
namespace
{
using namespace cloop_revisit;

uint64_t elapsed(Clock::time_point start)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - start).count();
}

int keyframe_slot(const GLOBAL_MAP & map, uint64_t id)
{
  const auto kf = std::find_if(map.KeyFDATA.begin(), map.KeyFDATA.end(),
    [id](const KEYFRAME & item) { return item.keyframe_id == id; });
  return kf == map.KeyFDATA.end() ? -1 : static_cast<int>(kf - map.KeyFDATA.begin());
}

// Inspect one visibility row and the ordered KF centres. The backward pass
// accumulates mapped path length ending at the closing KF, never the live tip.
std::vector<int> eligible_slots(const GLOBAL_MAP & map, int closing, const parameters & par)
{
  std::vector<int> slots;
  if (closing < 0 || static_cast<std::size_t>(closing) >= map.Vgraph.n_rows) {
    return slots;
  }
  const int limit = std::min(closing, closing + 1 - par.BA_max_n_kf_optimized);
  if (limit <= 0) {
    return slots;
  }
  double path = 0;
  for (int i = closing - 1; i >= 0; --i) {
    path += arma::norm(map.KeyFDATA[i + 1].t_c2n - map.KeyFDATA[i].t_c2n);
    if (!std::isfinite(path)) {
      break;
    }
    if (i < limit && map.Vgraph(closing, i) == 0 && path >= par.CL_min_historical_travel_m) {
      slots.push_back(i);
    }
  }
  if (static_cast<int>(slots.size()) <= par.CL_min_n_not_vl_kf) {
    slots.clear();
  }
  std::reverse(slots.begin(), slots.end());
  return slots;
}

double scene_depth(const GLOBAL_MAP & map, const KEYFRAME & closing)
{
  constexpr std::size_t sample_limit = 8;
  std::vector<double> samples;
  samples.reserve(sample_limit);
  const auto & ids = closing.Matched_landmark_ids;
  const std::size_t stride = std::max<std::size_t>(1, ids.size() / sample_limit);
  for (std::size_t i = 0, sampled = 0; i < ids.size() && sampled < sample_limit; i += stride, ++sampled) {
    std::size_t index;
    if (gmap_landmark_id::resolve_landmark_index(map, ids[i], index)) {
      const auto & xyz = map.AnchorsDATA[index].AnchorState;
      const double z = arma::dot(closing.Rn2c.row(2), (xyz - closing.t_c2n).t());
      if (std::isfinite(z) && z > 0.2) {
        samples.push_back(z);
      }
    }
  }
  if (samples.size() < 3) {
    return 0;
  }
  std::sort(samples.begin(), samples.end());
  return samples[samples.size() / 2];
}

struct HistoricalAppearance
{
  uint64_t id{0};
  uint64_t sequence{0};
  bool broad{true};
  cv::Mat descriptors;
  std::vector<LandmarkId> ids;
  uint64_t reference{0}, acquisition_copy_ns{0};
  gmap_consensus_acquisition::Context acquisition_context;
};

KEYFRAME identity_only(const KEYFRAME & source)
{
  KEYFRAME frame{};
  frame.keyframe_id = source.keyframe_id;
  frame.session_id = source.session_id;
  frame.epoch_id = source.epoch_id;
  frame.t_c2n = source.t_c2n;
  return frame;
}

}  // namespace

bool Gslam::Revisit_current(const gmap_admitted_cloop::Eligibility & e) const
{
  return e.map_lifetime == map_lifetime_ &&
         e.closing_query_generation == closing_query_generation_.load();
}

void Gslam::Offer_revisit_query(const GLOBAL_MAP & map, const gmap_admitted_cloop::Eligibility & e)
{
  const auto now = Clock::now();
  const uint64_t ordinal = ++revisit_.ordinal;
  revisit_.note(EventType::Admitted, e, 0, ordinal);
  revisit_.note(EventType::Offered, e, 0, ordinal);
  const int closing = keyframe_slot(map, e.keyframe_id);
  const auto slots = eligible_slots(map, closing, PAR);
  if (closing < 0) {
    revisit_.note(EventType::Ineligible, e, 0, ordinal);
    return;
  }
  const auto & kf = map.KeyFDATA[closing];
  if (consensus_acquisition_) {
    try {
      auto pose = gmap_consensus_acquisition::Frame(kf);
      consensus_acquisition_->attach_original(pose);
      consensus_acquisition_->admit({
        {e.map_lifetime, e.closing_query_generation, correction_epoch_, auth_map_seq_},
        ordinal, std::move(pose), "admitted",
        {PAR.Mono_cam_fc_u, PAR.Mono_cam_fc_v, PAR.Mono_cam_cc_u, PAR.Mono_cam_cc_v,
          PAR.Mono_cam_alpha_c, PAR.Mono_cam_distortions[0], PAR.Mono_cam_distortions[1]}});
    } catch (...) { consensus_acquisition_->loss(); }
  }
  const double depth = slots.empty() ? 0 : scene_depth(map, kf);
  revisit_.note(EventType::Metadata, e, 0, ordinal, elapsed(now), auth_map_seq_);
  const auto screen_start = Clock::now();
  Query query{};
  query.original = e;
  query.ordinal = ordinal;
  query.arrival = now;
  // Missing or unsupported depth leaves the shortlist in oldest-first order.
  if (depth > 0) {
    for (int index : slots) {
      const double rank = arma::norm(map.KeyFDATA[index].t_c2n - kf.t_c2n) / depth;
      if (rank < query.spatial_rank) {
        query.spatial_rank = rank;
        query.priority_id = map.KeyFDATA[index].keyframe_id;
      }
    }
  }
  revisit_.note(EventType::Screened, e, query.priority_id, ordinal,
    elapsed(screen_start), auth_map_seq_);
  if (slots.empty() || !e.p_L_original_valid) {
    revisit_.note(EventType::Ineligible, e, 0, ordinal);
    return;
  }
  revisit_.note(EventType::QueryRetained, e, 0, ordinal);
  revisit_.retain(std::move(query));
}

void Gslam::Run_revisit_appearance(CLOOP & cloop, LaunchBudget budget,
  const std::function<void()> & after_match)
{
  Query query;
  cv::Mat image;
  gmap_consensus_acquisition::Context image_context;
  {
    std::lock_guard<std::mutex> lock(mutex_get_gm);
    if (revisit_.queries.empty() || !auth_gmap_) {
      return;
    }
    if (!budget.ready()) {
      revisit_.note(EventType::AppearanceDeferred);
      return;
    }
    auto best = std::min_element(revisit_.queries.begin(), revisit_.queries.end(),
      [this](const Query & a, const Query & b) { return revisit_.prefers(a, b); });
    query = std::move(*best);
    revisit_.queries.erase(best);
    revisit_.note(EventType::QueryStarted, query.original, 0, query.ordinal);
    if (query.descriptors.empty()) {
      const auto start = Clock::now();
      const auto & map = auth_gmap_->Authoritative_map();
      const int closing = keyframe_slot(map, query.original.keyframe_id);
      if (closing >= 0 && Revisit_current(query.original)) {
        // Authoritative KF images are immutable after admission. Hold an
        // owning OpenCV reference across unlock and only read its pixels.
        image = map.KeyFDATA[closing].frame;
      }
      if (consensus_acquisition_) {
        image_context = {query.original.map_lifetime, query.original.closing_query_generation,
          correction_epoch_, auth_map_seq_};
      }
      revisit_.note(EventType::ImageExtract, query.original, 0, query.ordinal,
        elapsed(start), auth_map_seq_);
    }
  }

  bool complete = false;
  if (query.descriptors.empty() && budget.ready()) {
    const auto start = Clock::now();
    if (!image.empty()) {
      cloop.Extract_query_features(image, query.points, query.descriptors);
    }
    {
      std::lock_guard<std::mutex> lock(mutex_get_gm);
      revisit_.note(EventType::Orb, query.original, 0, query.ordinal, elapsed(start));
    }
    if (consensus_acquisition_) {
      query.acquisition_query = consensus_acquisition_->query(query.original.keyframe_id,
        query.ordinal, image_context, query.points, query.descriptors);
    }
    // FLANN k=2 also needs at least two descriptors in its target.
    complete = query.descriptors.rows < 2;
  }
  while (!complete && query.descriptors.rows >= 2 && budget.ready()) {
    HistoricalAppearance work;
    const bool priority_pending = !query.priority_done;
    {
      std::lock_guard<std::mutex> lock(mutex_get_gm);
      if (!auth_gmap_ || !Revisit_current(query.original)) {
        break;
      }
      const auto & map = auth_gmap_->Authoritative_map();
      const auto enum_start = Clock::now();
      const int closing = keyframe_slot(map, query.original.keyframe_id);
      const auto slots = eligible_slots(map, closing, PAR);
      int historical = -1;
      if (priority_pending && query.priority_id) {
        const int preferred = keyframe_slot(map, query.priority_id);
        if (std::binary_search(slots.begin(), slots.end(), preferred)) {
          historical = preferred;
          work.broad = false;
        }
      }
      if (historical < 0) {
        const int after = keyframe_slot(map, query.broad_after);
        const auto next = std::find_if(slots.begin(), slots.end(), [&](int index) {
            return index > after && map.KeyFDATA[index].keyframe_id != query.priority_id;
          });
        if (next != slots.end()) {
          historical = *next;
        }
      }
      revisit_.note(EventType::Enumeration, query.original, 0, query.ordinal,
        elapsed(enum_start), auth_map_seq_);
      if (historical < 0) {
        complete = true;
        break;
      }
      // Reserve the complete historical work unit, including descriptor
      // extraction and matcher construction, before launching it.
      if (!budget.take()) {
        break;
      }
      const auto copy_start = Clock::now();
      const auto & frame = map.KeyFDATA[historical];
      work.id = frame.keyframe_id;
      work.sequence = auth_map_seq_;
      for (LandmarkId id : frame.Matched_landmark_ids) {
        std::size_t index;
        if (gmap_landmark_id::resolve_landmark_index(map, id, index) &&
          !map.AnchorsDATA[index].Descriptor.empty())
        {
          work.descriptors.push_back(map.AnchorsDATA[index].Descriptor);
          work.ids.push_back(id);
        }
      }
      revisit_.note(EventType::Descriptors, query.original, work.id, query.ordinal,
        elapsed(copy_start), work.sequence);
      if (consensus_acquisition_) {
        work.acquisition_copy_ns = elapsed(copy_start);
        const auto ref = map.idx_ref_pose_slam;
        if (ref >= 0 && static_cast<std::size_t>(ref) < map.KeyFDATA.size()) {
          work.reference = map.KeyFDATA[ref].keyframe_id;
        }
        work.acquisition_context = {query.original.map_lifetime,
          query.original.closing_query_generation, correction_epoch_, work.sequence};
      }
    }

    query.priority_done = true;
    if (work.broad) {
      query.broad_after = work.id;
      if (priority_pending) {
        query.priority_id = 0;
      }
    }
    const auto match_start = Clock::now();
    Candidate candidate{query.original, query.ordinal, query.arrival, work.id,
      work.sequence, work.broad, {}};
    std::vector<cv::DMatch> matches;
    if (!work.descriptors.empty()) {
      matches = cloop.Match_historical_descriptors(work.descriptors, query.descriptors);
      for (const auto & match : matches) {
        if (match.queryIdx >= 0 && static_cast<std::size_t>(match.queryIdx) < work.ids.size() &&
          match.trainIdx >= 0 && static_cast<std::size_t>(match.trainIdx) < query.points.size())
        {
          candidate.matches.push_back({work.ids[match.queryIdx], query.points[match.trainIdx].pt});
        }
      }
    }
    const auto match_ns = elapsed(match_start);
    if (after_match) {
      after_match();
    }
    const bool overrun = budget.expired();
    const auto appearance_id = consensus_acquisition_ ? consensus_acquisition_->next_id() : 0;
    candidate.acquisition_appearance = appearance_id;
    const auto usable = candidate.matches.size();
    const bool useful = static_cast<int>(usable) > PAR.CL_min_n_matches;
    {
      std::lock_guard<std::mutex> lock(mutex_get_gm);
      revisit_.lsh_runs += !work.descriptors.empty();
      revisit_.note(work.broad ? EventType::MatchBroad : EventType::MatchPriority,
        query.original, work.id, query.ordinal, match_ns, work.sequence,
        0, work.descriptors.empty() ? 0 : 1, overrun ? "completed_after_ceiling" : "");
      if (useful) {
        revisit_.note(EventType::CandidateDiscovered, candidate.original, work.id,
          candidate.ordinal, 0, work.sequence);
        if (Revisit_current(candidate.original)) {
          const auto retain_start = Clock::now();
          revisit_.retain(std::move(candidate));
          revisit_.note(EventType::CandidateMaintenance, query.original, work.id,
            query.ordinal, elapsed(retain_start), work.sequence);
        } else {
          revisit_.note(EventType::CandidateObsolete, candidate.original, work.id, query.ordinal);
        }
      }
    }
    if (consensus_acquisition_) {
      try {
        consensus_acquisition_->appearance(appearance_id, query.original.keyframe_id, work.id,
          work.reference, query.ordinal, work.acquisition_context, work.broad, query.acquisition_query,
          work.descriptors, work.ids, matches, usable, useful, match_ns, work.acquisition_copy_ns);
      } catch (...) { consensus_acquisition_->loss(); }
    }
  }

  std::lock_guard<std::mutex> lock(mutex_get_gm);
  if (!Revisit_current(query.original)) {
    revisit_.note(EventType::QueryObsolete, query.original, 0, query.ordinal);
  } else if (complete) {
    revisit_.note(EventType::QueryComplete, query.original, 0, query.ordinal);
  } else if (revisit_.aged(query.ordinal, query.arrival, Clock::now())) {
    revisit_.note(EventType::QueryExpired, query.original, 0, query.ordinal);
  } else {
    revisit_.note(query.priority_done ? EventType::QueryPartial : EventType::QueryDeferred,
      query.original, query.broad_after, query.ordinal);
    revisit_.note(EventType::AppearanceDeferred, query.original, query.broad_after, query.ordinal);
    revisit_.retain(std::move(query));
  }
}

void Gslam::Run_revisit_verification(CLOOP & cloop, LaunchBudget budget,
  const std::function<void()> & after_fit)
{
  while (budget.ready()) {
    Candidate candidate{};
    Evidence evidence;
    std::vector<int> indices;
    std::vector<cv::Point2d> pixels;
    std::optional<gmap_consensus_acquisition::Fit> acquisition;
    {
      std::lock_guard<std::mutex> lock(mutex_get_gm);
      if (revisit_.candidates.empty() || !auth_gmap_) {
        return;
      }
      if (!cloop.Can_verify_retained()) {
        revisit_.note(EventType::PnpDeferred, {}, 0, 0, 0, 0, 0, 0, "proposal_busy");
        return;
      }
      if (!budget.ready()) {
        break;
      }
      const auto start = Clock::now();
      auto best = std::min_element(revisit_.candidates.begin(), revisit_.candidates.end(),
        [this](const Candidate & a, const Candidate & b) {
          const bool a_old = revisit_.ordinal - a.ordinal >= fairness_age;
          const bool b_old = revisit_.ordinal - b.ordinal >= fairness_age;
          if (a_old != b_old) {
            return a_old;
          }
          return a_old && a.ordinal != b.ordinal ? a.ordinal < b.ordinal : State::prefers(a, b);
        });
      if (!Revisit_current(best->original)) {
        revisit_.note(EventType::CandidateObsolete, best->original, best->historical, best->ordinal);
        revisit_.candidates.erase(best);
        continue;
      }
      const auto & map = auth_gmap_->Authoritative_map();
      const int closing = keyframe_slot(map, best->original.keyframe_id);
      const int historical = keyframe_slot(map, best->historical);
      const auto slots = eligible_slots(map, closing, PAR);
      GLOBAL_MAP geometry{};
      auto & ref = geometry.idx_ref_pose_slam;
      if (std::binary_search(slots.begin(), slots.end(), historical) &&
        map.idx_ref_pose_slam >= 0 && map.idx_ref_pose_slam <= closing &&
        static_cast<std::size_t>(map.idx_ref_pose_slam) < map.KeyFDATA.size())
      {
        const auto & historical_kf = map.KeyFDATA[historical];
        const std::unordered_set<LandmarkId> observed(
          historical_kf.Matched_landmark_ids.begin(), historical_kf.Matched_landmark_ids.end());
        std::vector<Correspondence> usable;
        for (const auto & match : best->matches) {
          std::size_t index;
          if (observed.count(match.landmark) &&
            gmap_landmark_id::resolve_landmark_index(map, match.landmark, index))
          {
            const auto & anchor = map.AnchorsDATA[index];
            if (anchor.AnchorState.is_finite()) {
              G_ANCHOR point{};
              point.id = anchor.id;
              point.AnchorState = anchor.AnchorState;
              indices.push_back(static_cast<int>(geometry.AnchorsDATA.size()));
              geometry.AnchorsDATA.push_back(std::move(point));
              pixels.push_back(match.pixel);
              usable.push_back(match);
            }
          }
        }
        evidence = quantized_evidence(usable);
      }
      const auto log_geometry = [&] {
          revisit_.note(EventType::Geometry, best->original, best->historical, best->ordinal,
            elapsed(start), auth_map_seq_);
        };
      if (static_cast<int>(indices.size()) <= std::max(3, PAR.CL_min_n_matches)) {
        log_geometry();
        revisit_.note(EventType::StaleEvidence, best->original, best->historical, best->ordinal);
        revisit_.candidates.erase(best);
        continue;
      }
      if (revisit_.suppressed(best->historical, evidence)) {
        log_geometry();
        revisit_.note(EventType::RetrySuppressed, best->original, best->historical, best->ordinal);
        revisit_.candidates.erase(best);
        continue;
      }
      const auto & closing_kf = map.KeyFDATA[closing];
      geometry.KeyFDATA.push_back(closing_kf);
      auto & owned_closing = geometry.KeyFDATA.front();
      if (consensus_acquisition_ || consensus_shadow_) {
        auto & out = acquisition.emplace();
        out.defer_diagnostics = !consensus_acquisition_;
        out.seed = {best->original.map_lifetime, best->original.closing_query_generation,
          correction_epoch_, auth_map_seq_};
        out.ordinal = best->ordinal;
        out.appearance = best->acquisition_appearance;
        out.historical = best->historical;
        out.reference = map.KeyFDATA[map.idx_ref_pose_slam].keyframe_id;
        out.closing_pose.emplace(closing_kf);
        out.closing_pose->original_local_camera = best->original.p_L_original;
        out.closing_pose->local_valid = best->original.p_L_original_valid;
        out.historical_pose.emplace(map.KeyFDATA[historical]);
        out.reference_pose.emplace(map.KeyFDATA[map.idx_ref_pose_slam]);
        if (consensus_acquisition_) {
          consensus_acquisition_->attach_original(*out.closing_pose);
          consensus_acquisition_->attach_original(*out.historical_pose);
          consensus_acquisition_->attach_original(*out.reference_pose);
        }
        out.image_width = closing_kf.frame.cols;
        out.image_height = closing_kf.frame.rows;
      }
      if (consensus_acquisition_) {
        owned_closing.frame.release();
        owned_closing.Descriptors_all.release();
      } else {
        owned_closing.frame = closing_kf.frame.clone();
        owned_closing.Descriptors_all = closing_kf.Descriptors_all.clone();
      }
      owned_closing.Matched_landmark_ids.clear();
      owned_closing.UV_Matched_points.clear();
      owned_closing.t_c2n_local_original = best->original.p_L_original;
      owned_closing.local_original_valid = best->original.p_L_original_valid;
      geometry.KeyFDATA.push_back(identity_only(map.KeyFDATA[historical]));
      if (map.idx_ref_pose_slam == closing || map.idx_ref_pose_slam == historical) {
        ref = map.idx_ref_pose_slam == closing ? 0 : 1;
      } else {
        ref = 2;
        geometry.KeyFDATA.push_back(identity_only(map.KeyFDATA[map.idx_ref_pose_slam]));
      }
      geometry.Vgraph.zeros(geometry.KeyFDATA.size(), geometry.KeyFDATA.size());
      geometry.next_landmark_id = map.next_landmark_id;
      gmap_landmark_id::rebuild_id_to_index(geometry);
      log_geometry();
      if (!budget.take()) {
        break;
      }
      candidate = std::move(*best);
      revisit_.candidates.erase(best);
      revisit_.note(EventType::CandidateStarted, candidate.original, candidate.historical,
        candidate.ordinal, 0, auth_map_seq_);
      cloop.Install_detection_extract(std::move(geometry), auth_map_seq_);
      cloop.Set_map_lifetime_and_epoch(candidate.original.map_lifetime, correction_epoch_);
      cloop.Set_closing_query_generation(candidate.original.closing_query_generation);
    }

    const auto start = Clock::now();
    const bool observation_only =
      consensus_acquisition_ != nullptr || consensus_operational_;
    const bool fit = cloop.Verify_retained(indices, pixels, static_cast<int>(candidate.ordinal),
      acquisition ? &*acquisition : nullptr, observation_only);
    const auto pnp_ns = elapsed(start);
    if (after_fit) {
      after_fit();
    }
    const bool overrun = budget.expired();
    if (consensus_acquisition_) {
      cloop.Clear_detection_extract();
      acquisition->id = consensus_acquisition_->next_id();
      std::optional<gmap_consensus_acquisition::Common> packet;
      const auto wait_start = gmap_consensus_acquisition::ns();
      bool current = false;
      {
        std::lock_guard<std::mutex> lock(mutex_get_gm);
        const auto copy_start = gmap_consensus_acquisition::ns();
        const gmap_consensus_acquisition::Context state{
          map_lifetime_, closing_query_generation_.load(), correction_epoch_, auth_map_seq_};
        current = auth_gmap_ && acquisition->seed.compatible(state);
        revisit_.note(EventType::Pnp, candidate.original, candidate.historical,
          candidate.ordinal, acquisition->finish_ns - acquisition->start_ns, acquisition->seed.sequence,
          0, 1, overrun ? "completed_after_ceiling" : "");
        if (current && fit) {
          revisit_.note(EventType::Acquired, candidate.original, candidate.historical,
            candidate.ordinal, 0, auth_map_seq_, 0, 0, "acquisition_only");
          try {
            packet = consensus_acquisition_->common(
              auth_gmap_->Authoritative_map(), *acquisition, state, revisit_.ordinal);
            packet->lock_wait_ns = copy_start - wait_start;
            packet->copy_ns = gmap_consensus_acquisition::ns() - copy_start;
          } catch (...) { consensus_acquisition_->loss(); }
          // Successful diagnostic fits are not graph attempts and must not
          // suppress verification of visually similar distinct closing KFs.
        } else if (current) {
          revisit_.remember(candidate.historical, std::move(evidence));
          revisit_.note(EventType::GeometricReject, candidate.original, candidate.historical, candidate.ordinal);
        } else {
          revisit_.note(EventType::CandidateObsolete, candidate.original, candidate.historical, candidate.ordinal);
        }
      }
      consensus_acquisition_->write_fit(*acquisition,
        !current ? "invalidated_after_fit" : fit ? "acquisition_only" : "geometric_reject");
      if (packet) { consensus_acquisition_->write_common(*packet); }
      if (consensus_shadow_ && acquisition->accepted) {
        try { consensus_shadow_->enqueue(std::move(*acquisition), 0, "acquisition_only"); }
        catch (...) { RCLCPP_WARN(get_logger(), "Consensus shadow could not retain an acquired fit"); }
      }
      continue;
    }
    if (consensus_operational_) {
      // Immediate single-fit dispatch is suppressed; retain evidence for consensus.
      // Successful fits must not suppress verification of other distinct closing KFs.
      cloop.Clear_detection_extract();
      {
        std::lock_guard<std::mutex> lock(mutex_get_gm);
        revisit_.note(EventType::Pnp, candidate.original, candidate.historical,
          candidate.ordinal, pnp_ns, 0, 0, 1, overrun ? "completed_after_ceiling" : "");
        if (Revisit_current(candidate.original)) {
          if (fit) {
            revisit_.note(EventType::Acquired, candidate.original, candidate.historical,
              candidate.ordinal, 0, auth_map_seq_, 0, 0, "operational_consensus_withheld");
          } else {
            revisit_.remember(candidate.historical, std::move(evidence));
            revisit_.note(EventType::GeometricReject, candidate.original, candidate.historical,
              candidate.ordinal);
          }
        } else {
          revisit_.note(EventType::CandidateObsolete, candidate.original, candidate.historical,
            candidate.ordinal);
        }
      }
      if (acquisition && acquisition->accepted) {
        try { consensus_shadow_->enqueue(std::move(*acquisition), 0, "operational_withheld"); }
        catch (...) { RCLCPP_WARN(get_logger(), "Consensus shadow could not retain an operational fit"); }
      }
      continue;
    }
    uint64_t proposal = 0;
    const bool published = Publish_detection_result(cloop, &proposal);
    {
      std::lock_guard<std::mutex> lock(mutex_get_gm);
      revisit_.note(EventType::Pnp, candidate.original, candidate.historical,
        candidate.ordinal, pnp_ns, 0, proposal, 1, overrun ? "completed_after_ceiling" : "");
      if (published) {
        revisit_.note(EventType::Published, candidate.original, candidate.historical,
          candidate.ordinal, 0, auth_map_seq_, proposal);
      }
      if (Revisit_current(candidate.original)) {
        revisit_.remember(candidate.historical, std::move(evidence));
        if (!published) {
          revisit_.note(fit ? EventType::ProposalBusy : EventType::GeometricReject,
            candidate.original, candidate.historical, candidate.ordinal);
        }
      } else if (!published) {
        revisit_.note(EventType::CandidateObsolete, candidate.original, candidate.historical, candidate.ordinal);
      }
    }
    if (acquisition && acquisition->accepted) {
      try { consensus_shadow_->enqueue(std::move(*acquisition), proposal,
          published ? "published" : "normal_not_published"); }
      catch (...) { RCLCPP_WARN(get_logger(), "Consensus shadow could not retain a verified fit"); }
    }
  }
  std::lock_guard<std::mutex> lock(mutex_get_gm);
  if (!revisit_.candidates.empty()) {
    revisit_.note(EventType::PnpDeferred);
  }
}

void Gslam::Flush_consensus_shadow()
{
  auto & shadow = *consensus_shadow_;
  if (shadow.report_output_failure()) {
    RCLCPP_WARN(get_logger(), "Consensus shadow telemetry unavailable or at its output limit");
  }
  if (!shadow.active()) { return; }
  namespace acq = gmap_consensus_acquisition;
  const auto context = [&]() -> acq::Context {
      return {map_lifetime_, closing_query_generation_.load(), correction_epoch_, auth_map_seq_};
    };
  try {
    do {
      acq::Context initial;
      uint64_t ordinal;
      {
        std::lock_guard<std::mutex> lock(mutex_get_gm);
        initial = context();
        ordinal = revisit_.ordinal;
      }
      if (!shadow.prepare(initial, ordinal, acq::ns())) { continue; }
      acq::Common packet;
      const auto wait_start = acq::ns();
      {
        std::lock_guard<std::mutex> lock(mutex_get_gm);
        const auto copy_start = acq::ns();
        packet.state = context();
        packet.lock_wait_ns = copy_start - wait_start;
        if (initial.compatible(packet.state) && auth_gmap_) {
          packet.complete = true;
          acq::extract_geometry(auth_gmap_->Authoritative_map(), shadow.request(), packet, true);
          packet.pending_local_sync = auth_gmap_->Sync_admit_mode() == gmap_visual_sync::AdmitMode::Suspend;
        }
        packet.copy_ns = acq::ns() - copy_start;
      }
      shadow.evaluate(std::move(packet), false, true);
      acq::Context current;
      {
        std::lock_guard<std::mutex> lock(mutex_get_gm);
        current = context();
      }
      shadow.confirm(current);
    } while (shadow.has_pending());
  } catch (...) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Consensus shadow evaluation failed");
  }
}

void Gslam::Try_submit_operational_consensus(CLOOP & cloop)
{
  if (!consensus_operational_ || !consensus_shadow_) { return; }
  auto & shadow = *consensus_shadow_;
  const auto nomination = shadow.operational_nomination(3);
  if (!nomination.eligible) {
    if (std::string_view(nomination.reason) != "insufficient_support" &&
      std::string_view(nomination.reason) != "duplicate_submit" &&
      std::string_view(nomination.reason) != "unchanged_rejected")
    {
      RCLCPP_DEBUG(get_logger(), "Operational consensus not eligible: %s", nomination.reason);
    }
    return;
  }
  if (!cloop.Can_verify_retained()) {
    RCLCPP_DEBUG(get_logger(),
      "Operational consensus mature but proposal slot unavailable (fit=%llu closing=%llu)",
      static_cast<unsigned long long>(nomination.fit_id),
      static_cast<unsigned long long>(nomination.closing));
    return;
  }
  // Freshness: nomination seed must still match the live map context.
  {
    std::lock_guard<std::mutex> lock(mutex_get_gm);
    const gmap_consensus_acquisition::Context live{
      map_lifetime_, closing_query_generation_.load(), correction_epoch_, auth_map_seq_};
    if (!nomination.seed.compatible(live)) {
      RCLCPP_WARN(get_logger(),
        "Operational consensus nomination stale before publication (fit=%llu)",
        static_cast<unsigned long long>(nomination.fit_id));
      return;
    }
    if (auth_gmap_) {
      const auto & map = auth_gmap_->Authoritative_map();
      if (gmap_authoritative_loop::find_kf_index_by_id(map, nomination.closing) < 0 ||
        gmap_authoritative_loop::find_kf_index_by_id(map, nomination.reference) < 0 ||
        gmap_authoritative_loop::find_kf_index_by_id(map, nomination.historical) < 0)
      {
        RCLCPP_WARN(get_logger(),
          "Operational consensus nomination missing endpoint identity (closing=%llu)",
          static_cast<unsigned long long>(nomination.closing));
        return;
      }
    }
  }
  auto prop = cloop_consensus_shadow::build_operational_proposal(
    nomination, cloop.Allocate_proposal_id());
  if (prop.inlier_landmark_ids.size() < 4) {
    RCLCPP_WARN(get_logger(), "Operational consensus proposal lacks inliers (fit=%llu)",
      static_cast<unsigned long long>(nomination.fit_id));
    return;
  }
  if (!cloop.Install_pending_proposal(std::move(prop))) {
    return;
  }
  uint64_t proposal = 0;
  const bool published = Publish_detection_result(cloop, &proposal);
  if (published) {
    shadow.note_operational_submit(nomination);
    std::lock_guard<std::mutex> lock(mutex_get_gm);
    gmap_admitted_cloop::Eligibility original{};
    original.keyframe_id = nomination.closing;
    original.map_lifetime = nomination.seed.lifetime;
    original.closing_query_generation = nomination.seed.generation;
    original.p_L_original = nomination.p_L_original;
    original.p_L_original_valid = nomination.local_valid;
    revisit_.note(EventType::Published, original, nomination.historical, nomination.fit.ordinal,
      0, auth_map_seq_, proposal, 0, "operational_consensus");
  } else {
    shadow.note_operational_rejection("publication_slot_unavailable");
  }
}

void Gslam::Run_revisit_turn(CLOOP & cloop)
{
  const auto start = Clock::now();
  Deliver_proposal_outcomes(cloop);
  {
    std::lock_guard<std::mutex> lock(mutex_get_gm);
    const auto expire = [&](auto & entries, EventType event) {
        entries.erase(std::remove_if(entries.begin(), entries.end(), [&](const auto & entry) {
          if (!revisit_.aged(entry.ordinal, entry.arrival, start)) {
            return false;
          }
          revisit_.note(event, entry.original, 0, entry.ordinal);
          return true;
        }), entries.end());
      };
    expire(revisit_.queries, EventType::QueryExpired);
    expire(revisit_.candidates, EventType::CandidateExpired);
  }
  Run_revisit_verification(cloop,
    {revisit_pnp_budget_, Clock::now() + std::chrono::milliseconds(revisit_pnp_ms_)});
  Run_revisit_appearance(cloop,
    {revisit_match_budget_, Clock::now() + std::chrono::milliseconds(revisit_appearance_ms_)});
  std::lock_guard<std::mutex> lock(mutex_get_gm);
  revisit_.note(EventType::Turn, {}, 0, 0, elapsed(start));
}

void Gslam::Flush_revisit_events()
{
  std::vector<cloop_revisit::Event> events;
  std::deque<gmap_consensus_acquisition::Admission> admissions;
  uint64_t dropped;
  uint64_t current_ordinal;
  std::size_t query_peak;
  std::size_t candidate_peak;
  {
    std::lock_guard<std::mutex> lock(mutex_get_gm);
    if (consensus_acquisition_) { admissions = consensus_acquisition_->drain(); }
    if (revisit_.events.empty() && admissions.empty()) { return; }
    events.swap(revisit_.events);
    dropped = revisit_.lost_trace_rows;
    current_ordinal = revisit_.ordinal;
    query_peak = revisit_.query_peak;
    candidate_peak = revisit_.candidate_peak;
  }
  static constexpr const char * names[]{
    "admitted", "offered", "screened", "ineligible", "query_retained", "query_deferred",
    "query_partial", "query_complete", "query_overflow", "query_expired", "query_obsolete",
    "appearance_deferred", "metadata", "enumeration", "image_extract", "orb", "descriptors",
    "match_priority", "match_broad", "candidate_retained", "candidate_duplicate",
    "candidate_overflow", "candidate_expired", "candidate_obsolete", "retry_suppressed",
    "geometry", "stale_evidence", "pnp_deferred", "pnp", "geometric_reject", "proposal_busy",
    "published", "authoritative_outcome", "turn", "query_started", "candidate_discovered",
    "candidate_started", "candidate_maintenance", "acquired"};
  static_assert(std::size(names) == static_cast<std::size_t>(EventType::Count));
  for (const auto & admission : admissions) {
    consensus_acquisition_->write_admission(admission);
  }
  for (const auto & event : events) {
    const auto render = [&](auto & record) {
      record.put("event", names[static_cast<std::size_t>(event.type)]);
      record.put("closing", event.closing);
      record.put("historical", event.historical);
      record.put("lifetime", event.lifetime);
      record.put("generation", event.generation);
      record.put("ordinal", event.ordinal);
      record.put("live_ordinal", current_ordinal);
      record.put("map_sequence", event.map_sequence);
      record.put("proposal", event.proposal);
      record.put("work_units", event.work_units);
      record.put("outcome", event.outcome);
      record.put("elapsed_ns", event.elapsed_ns);
      record.put("queries", event.pending_queries);
      record.put("candidates", event.pending_candidates);
      record.put("query_peak", query_peak);
      record.put("candidate_peak", candidate_peak);
      record.put("lost_trace_rows", dropped);
    };
    gmap_revisit_shadow::log("experimental_scheduler", render);
    if (consensus_acquisition_) {
      consensus_acquisition_->record("scheduler", render);
    }
  }
  if (consensus_acquisition_) { consensus_acquisition_->summary(dropped, false); }
}

}  // namespace globalslam
