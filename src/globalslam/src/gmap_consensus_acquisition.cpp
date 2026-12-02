#include "gmap_consensus_acquisition.hpp"

#include <algorithm>
#include <set>
#include <stdexcept>
#include <utility>

#include "gmap_landmark_identity.hpp"
#include "gmap_revisit_shadow_geometry.hpp"

namespace gmap_consensus_acquisition
{
namespace
{
using gmap_revisit_shadow::rotation;
using gmap_revisit_shadow::xyz_array;

void context(Object & row, const Context & c)
{
  row.put("lifetime", c.lifetime);
  row.put("generation", c.generation);
  row.put("correction_epoch", c.correction_epoch);
  row.put("map_sequence", c.sequence);
}

void frame(Object & row, const Frame & f)
{
  row.put("kf", f.id);
  row.put("session", std::vector<unsigned int>(f.session.begin(), f.session.end()));
  row.put("estimator_epoch", f.estimator_epoch);
  row.put("source_time_ms", f.image_ms);
  row.put("centre_nav", xyz_array(f.centre));
  row.put("nav_to_camera", rotation(f.rotation));
  row.put("original_local_valid", f.local_valid);
  if (f.local_valid) {
    row.put("original_local_camera_nav", xyz_array(f.original_local_camera));
  }
  row.put("original_local_body_available", f.original_local_body.has_value());
  if (f.original_local_body && f.original_nav_to_body) {
    row.put("original_local_body_nav", xyz_array(*f.original_local_body));
    row.put("original_nav_to_body", rotation(*f.original_nav_to_body));
  }
  row.put("body_to_camera", rotation(f.body_to_camera));
  row.put("camera_lever_body", xyz_array(f.camera_lever));
}

std::string descriptor(const cv::Mat & bank, int index)
{
  constexpr char hex[]{"0123456789abcdef"};
  std::string value;
  value.reserve(64);
  for (int col = 0; col < bank.cols; ++col) {
    const auto byte = bank.ptr<uint8_t>(index)[col];
    value.push_back(hex[byte >> 4]);
    value.push_back(hex[byte & 15]);
  }
  return value;
}
}  // namespace

Frame::Frame(const KEYFRAME & kf)
: id(kf.keyframe_id), estimator_epoch(kf.epoch_id), session(kf.session_id),
  image_ms(kf.source_stamp_valid ? std::optional<long>{kf.source_time_ms} : std::nullopt),
  centre(kf.t_c2n), original_local_camera(kf.t_c2n_local_original),
  camera_lever(kf.t_c2r), rotation(kf.Rn2c), body_to_camera(kf.Rr2c),
  local_valid(kf.local_original_valid)
{}

Run::Run(const std::filesystem::path & path, uint64_t byte_limit, Options options)
: path_(path), options_(options), byte_limit_(byte_limit)
{
  if (std::filesystem::exists(path)) {
    throw std::runtime_error("Consensus acquisition output exists: " + path.string());
  }
  output_.open(path);
  if (!output_ || !record("start", [&](Object & row) {
    row.put("transaction_mode", "visual_acquisition_only");
    row.put("max_output_bytes", byte_limit_);
    row.put("pairs_per_fit", pair_limit);
    row.put("recent_distinct_closing", recent_limit);
    row.put("multi_candidate_enabled", options_.multi_candidate);
    row.put("candidates_per_closing_limit", candidates_per_closing_limit);
    row.put("recent_candidate_limit", recent_candidate_limit);
    row.put("recent_ordinal_horizon", ordinal_horizon);
    row.put("recent_residence_seconds", residence.count());
    row.put("max_admission_queue", admission_limit);
    row.put("max_original_local_poses", original_local_pose_limit);
    row.put("max_query_features", query_feature_limit);
    row.put("max_historical_population", historical_row_limit);
    row.put("max_historical_descriptor_versions", descriptor_dictionary_limit);
  })) {
    throw std::runtime_error("Cannot write consensus acquisition output: " + path.string());
  }
}

void Run::fail(const char * reason, bool repair_tail) noexcept
{
  failed_ = true;
  loss();
  output_.close();
  if (repair_tail) {
    std::error_code error;
    std::filesystem::resize_file(path_, written_, error);
    if (error) {
      std::fputs("GSLAM consensus acquisition could not remove a partial output record.\n", stderr);
    }
  }
  std::fprintf(stderr, "GSLAM consensus acquisition stopped: %s. Visual transactions remain suppressed.\n",
    reason);
}

void Run::remember_original(const KEYFRAME & kf)
{
  if (original_local_poses_.size() == original_local_pose_limit) {
    original_local_poses_.pop_front();
  }
  auto & original = original_local_poses_.emplace_back(kf);
  original.original_local_body = kf.r_N;
  original.original_nav_to_body = kf.Rn2r;
}

void Run::attach_original(Frame & frame) const
{
  const auto found = std::find_if(original_local_poses_.rbegin(), original_local_poses_.rend(),
    [&](const auto & old) {
      return old.id == frame.id && old.estimator_epoch == frame.estimator_epoch &&
             old.session == frame.session;
    });
  if (found != original_local_poses_.rend()) {
    frame.original_local_body = found->original_local_body;
    frame.original_nav_to_body = found->original_nav_to_body;
  }
}

void Run::admit(Admission admission)
{
  if (admissions_.size() == admission_limit) {
    admissions_.pop_front();
    loss();
  }
  admissions_.push_back(std::move(admission));
  admission_peak_.store(std::max(admission_peak_.load(), admissions_.size()));
}

void Run::invalidate(Context current, const char * reason)
{
  recent_.clear();
  original_local_poses_.clear();
  admit({current, 0, std::nullopt, reason});
}

void Run::retire_incompatible(Context current, uint64_t live, uint64_t now_ns, Common & out)
{
  const auto horizon_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(residence).count();
  const auto old_size = recent_.size();
  recent_.erase(std::remove_if(recent_.begin(), recent_.end(), [&](const auto & e) {
    return !e.seed.compatible(current) || live > e.ordinal + ordinal_horizon ||
           now_ns - e.finish_ns >= static_cast<uint64_t>(horizon_ns);
  }), recent_.end());
  out.retired += old_size - recent_.size();
}

void Run::trim_closing_overflow(uint64_t closing, Common & out)
{
  std::size_t count = 0;
  for (const auto & e : recent_) {
    if (e.closing == closing) { ++count; }
  }
  while (count > candidates_per_closing_limit) {
    const auto victim = std::find_if(recent_.begin(), recent_.end(),
      [&](const auto & e) { return e.closing == closing; });
    if (victim == recent_.end()) { break; }
    recent_.erase(victim);
    ++out.overflow_evicted;
    --count;
  }
}

void Run::trim_window_to_closing_limit(Common & out)
{
  auto distinct = [&] {
    std::set<uint64_t> ids;
    for (const auto & e : recent_) { ids.insert(e.closing); }
    return ids.size();
  };
  while (distinct() > recent_limit || recent_.size() > recent_candidate_limit) {
    if (recent_.empty()) { break; }
    const auto closing = recent_.front().closing;
    const auto old = recent_.size();
    recent_.erase(std::remove_if(recent_.begin(), recent_.end(),
      [&](const auto & e) { return e.closing == closing; }), recent_.end());
    const auto removed = old - recent_.size();
    out.retired += removed;
    if (options_.multi_candidate && removed) { out.overflow_evicted += removed; }
  }
}

void Run::annotate_window(Common & out) const
{
  out.multi_candidate = options_.multi_candidate;
  out.distinct_closings = 0;
  out.candidates_per_closing.clear();
  out.retained.clear();
  out.retained.reserve(recent_.size());
  std::map<uint64_t, std::size_t> counts;
  for (const auto & e : recent_) {
    ++counts[e.closing];
    RetainedCandidate row;
    row.fit = e.event;
    row.closing = e.closing;
    row.historical = e.historical;
    row.reference = e.reference;
    row.ordinal = e.ordinal;
    row.finish_ns = e.finish_ns;
    row.source_time_ms = e.source_time_ms;
    row.closing_xy_nav = e.closing_xy_nav;
    row.landmark_count = e.landmarks.size();
    row.complete = e.complete;
    out.retained.push_back(std::move(row));
  }
  out.distinct_closings = counts.size();
  for (const auto & [closing, count] : counts) {
    out.candidates_per_closing.emplace_back(closing, count);
  }
}

Common Run::common(const GLOBAL_MAP & map, const Fit & fit, Context current, uint64_t live)
{
  Common out;
  out.newest_event = fit.id;
  out.state = current;
  out.multi_candidate = options_.multi_candidate;
  const auto now = ns();
  retire_incompatible(current, live, now, out);

  if (!options_.multi_candidate) {
    // Legacy A2a contract: one retained representative per closing KF.
    const auto before_replace = recent_.size();
    recent_.erase(std::remove_if(recent_.begin(), recent_.end(),
      [&](const auto & e) { return e.closing == fit.closing_pose->id; }), recent_.end());
    out.retired += before_replace - recent_.size();
  }

  if (live <= fit.ordinal + ordinal_horizon) {
    if (!options_.multi_candidate) {
      if (recent_.size() == recent_limit) {
        recent_.pop_front();
        ++out.retired;
      }
    }
    Evidence newest;
    newest.event = fit.id;
    newest.ordinal = fit.ordinal;
    newest.closing = fit.closing_pose->id;
    newest.historical = fit.historical;
    newest.reference = fit.reference;
    newest.seed = fit.seed;
    newest.finish_ns = fit.finish_ns;
    newest.source_time_ms = fit.closing_pose->image_ms;
    newest.closing_xy_nav = std::array<double, 2>{
      fit.closing_pose->centre[0], fit.closing_pose->centre[1]};
    newest.complete = fit.total_input == fit.input.size();
    newest.landmarks.reserve(fit.input.size());
    for (const auto & pair : fit.input) { newest.landmarks.push_back(pair.landmark); }
    recent_.push_back(std::move(newest));
    out.retained_new_fit = true;
    if (options_.multi_candidate) {
      trim_closing_overflow(fit.closing_pose->id, out);
      trim_window_to_closing_limit(out);
    }
    recent_peak_.store(std::max(recent_peak_.load(), recent_.size()));
    overflow_peak_.store(std::max(overflow_peak_.load(), static_cast<std::size_t>(out.overflow_evicted)));
  }
  annotate_window(out);
  out.complete = out.retained_new_fit;
  extract_geometry(map, recent_, out);
  for (auto & f : out.frames) { attach_original(f); }
  return out;
}

void extract_geometry(const GLOBAL_MAP & map, const std::deque<Evidence> & evidence, Common & out,
  bool allow_survivors)
{
  std::set<uint64_t> frame_ids;
  std::map<uint64_t, CommonLandmark> landmarks;
  for (const auto & event : evidence) {
    out.events.push_back(event.event);
    frame_ids.insert({event.closing, event.historical, event.reference});
    out.complete &= event.complete;
    for (auto id : event.landmarks) {
      landmarks.try_emplace(id, CommonLandmark{id, std::nullopt, {}});
    }
  }
  for (auto & [id, landmark] : landmarks) {
    std::size_t index;
    if (gmap_landmark_id::resolve_landmark_index(map, LandmarkId{id}, index)) {
      const auto & xyz = map.AnchorsDATA[index].AnchorState;
      if (xyz.is_finite()) {
        landmark.xyz = xyz;
        landmark.status = "present";
      } else {
        landmark.status = "nonfinite_xyz";
      }
    }
    if (!allow_survivors) { out.complete &= landmark.xyz.has_value(); }
  }

  std::map<uint64_t, std::size_t> slots;
  for (std::size_t i = 0; i < map.KeyFDATA.size(); ++i) {
    const auto & kf = map.KeyFDATA[i];
    if (!frame_ids.count(kf.keyframe_id)) { continue; }
    slots.emplace(kf.keyframe_id, i);
    out.frames.emplace_back(kf);
    for (const auto id : kf.Matched_landmark_ids) {
      const auto found = landmarks.find(id.value);
      if (found != landmarks.end()) { found->second.owners.push_back(kf.keyframe_id); }
    }
  }
  for (auto id : frame_ids) {
    if (!slots.count(id)) { out.missing_frames.push_back(id); }
  }
  for (auto left = slots.begin(); left != slots.end(); ++left) {
    for (auto right = std::next(left); right != slots.end(); ++right) {
      if (left->second < map.Vgraph.n_rows && right->second < map.Vgraph.n_cols) {
        out.visibility.emplace_back(left->first, right->first, map.Vgraph(left->second, right->second));
      } else {
        out.complete = false;
      }
    }
  }
  if (!allow_survivors) {
    out.complete &= out.missing_frames.empty();
    for (const auto & member : evidence) {
      for (const auto id : member.landmarks) {
        const auto & owners = landmarks.at(id).owners;
        if (std::find(owners.begin(), owners.end(), member.historical) == owners.end()) {
          out.complete = false;
        }
      }
    }
  }
  for (auto & [id, landmark] : landmarks) { out.landmarks.push_back(std::move(landmark)); }
}

void Run::write_admission(const Admission & admission)
{
  record(admission.frame ? "admission" : "boundary", [&](Object & row) {
    context(row, admission.state);
    row.put("ordinal", admission.ordinal);
    row.put("reason", admission.reason);
    if (admission.frame) {
      row.put("calibration", std::vector<double>(admission.calibration.begin(), admission.calibration.end()));
      Object pose(row.field("pose"));
      frame(pose, *admission.frame);
    }
  });
}

uint64_t Run::query(uint64_t closing, uint64_t ordinal, Context state,
  const std::vector<cv::KeyPoint> & points, const cv::Mat & descriptors)
{
  const auto id = next_id();
  const bool format = descriptors.empty() || (descriptors.type() == CV_8UC1 && descriptors.cols == 32);
  const auto count = format ? std::min({points.size(), static_cast<std::size_t>(descriptors.rows),
      query_feature_limit}) : 0;
  const auto ok = record("query_features", [&](Object & row) {
    context(row, state);
    row.put("query", id);
    row.put("closing", closing);
    row.put("ordinal", ordinal);
    row.put("total_features", points.size());
    row.put("complete", format && count == points.size() && count == static_cast<std::size_t>(descriptors.rows));
    auto & features = row.field("features");
    features << '[';
    for (std::size_t i = 0; i < count; ++i) {
      if (i) { features << ','; }
      Object feature(features);
      feature.put("uv", std::vector<float>{points[i].pt.x, points[i].pt.y});
      feature.put("descriptor_hex", descriptor(descriptors, i));
    }
    features << ']';
  });
  return ok ? id : 0;
}

void Run::appearance(uint64_t id, uint64_t closing, uint64_t historical, uint64_t reference,
  uint64_t ordinal, Context state, bool broad, uint64_t query_id, const cv::Mat & matrix,
  const std::vector<LandmarkId> & owners, const std::vector<cv::DMatch> & matches,
  std::size_t usable, bool accepted, uint64_t matcher_ns, uint64_t descriptor_copy_ns)
{
  std::map<DescriptorKey, uint64_t> additions;
  const auto ok = record("appearance", [&](Object & row) {
    context(row, state);
    row.put("appearance", id);
    row.put("closing", closing);
    row.put("historical", historical);
    row.put("reference", reference);
    row.put("ordinal", ordinal);
    row.put("route", broad ? "broad" : "priority");
    row.put("query", query_id);
    row.put("descriptor_rows", owners.size());
    row.put("matcher_pairs", matches.size());
    row.put("usable_pairs", usable);
    row.put("outcome", owners.empty() ? "empty_historical_descriptors" :
      (accepted ? "useful_appearance" : "no_useful_match"));
    row.put("matcher_ns", matcher_ns);
    row.put("descriptor_copy_ns", descriptor_copy_ns);
    const auto population = matrix.type() == CV_8UC1 && matrix.cols == 32 ?
      std::min({owners.size(), static_cast<std::size_t>(matrix.rows), historical_row_limit}) : 0;
    std::vector<uint64_t> references;
    auto & added = row.field("new_history_descriptors");
    added << '[';
    for (std::size_t i = 0; i < population; ++i) {
      DescriptorKey key{state.lifetime, owners[i].value, descriptor(matrix, i)};
      const auto old = descriptors_.find(key);
      const auto current = additions.find(key);
      if (old != descriptors_.end()) {
        references.push_back(old->second);
      } else if (current != additions.end()) {
        references.push_back(current->second);
      } else if (descriptors_.size() + additions.size() < descriptor_dictionary_limit) {
        if (!additions.empty()) { added << ','; }
        const auto entry = descriptors_.size() + additions.size() + 1;
        Object item(added);
        item.put("descriptor", entry);
        item.put("landmark", owners[i].value);
        item.put("hex", std::get<2>(key));
        references.push_back(entry);
        additions.emplace(std::move(key), entry);
      } else {
        references.push_back(0);
      }
    }
    added << ']';
    const auto missing = owners.size() - population + std::count(references.begin(), references.end(), 0);
    descriptor_missing_ += missing;
    row.put("historical_descriptor_refs", references);
    row.put("descriptor_rows_missing", missing);
    row.put("descriptor_payload_complete", missing == 0 && query_id != 0);
    const auto count = std::min(matches.size(), pair_limit);
    row.put("pairs_complete", count == matches.size());
    auto & pairs = row.field("matches");
    pairs << '[';
    for (std::size_t i = 0; i < count; ++i) {
      if (i) { pairs << ','; }
      const auto & m = matches[i];
      Object pair(pairs);
      pair.put("historical_row", m.queryIdx);
      pair.put("landmark", m.queryIdx >= 0 && static_cast<std::size_t>(m.queryIdx) < owners.size() ?
        std::optional<uint64_t>{owners[m.queryIdx].value} : std::nullopt);
      pair.put("query_row", m.trainIdx);
      pair.put("distance", m.distance);
    }
    pairs << ']';
  });
  if (ok) { descriptors_.merge(additions); }
}

void Run::write_fit(const Fit & fit, const char * terminal)
{
  incomplete_fits_ += fit.total_input != fit.input.size();
  record("verification", [&](Object & row) {
    context(row, fit.seed);
    row.put("fit", fit.id);
    row.put("appearance", fit.appearance);
    row.put("ordinal", fit.ordinal);
    row.put("closing", fit.closing_pose->id);
    row.put("historical", fit.historical);
    row.put("reference", fit.reference);
    row.put("start_ns", fit.start_ns);
    row.put("finish_ns", fit.finish_ns);
    row.put("diagnostic_ns", fit.diagnostic_ns);
    row.put("outcome", terminal);
    row.put("solver_accepted", fit.accepted);
    row.put("solver_reason", fit.reason);
    row.put("gates_evaluated", fit.gates_evaluated);
    row.put("mean_px", fit.gates_evaluated ? std::optional<double>{fit.mean_px} : std::nullopt);
    row.put("d_xy", fit.returned_count ? std::optional<double>{fit.d_xy} : std::nullopt);
    row.put("radius_m", fit.radius_m);
    row.put("xy_gate_m", fit.xy_gate_m);
    row.put("mean_px_limit", fit.mean_px_limit);
    row.put("calibration", std::vector<double>(fit.calibration.begin(), fit.calibration.end()));
    row.put("image_size", std::vector<int>{fit.image_width, fit.image_height});
    for (const auto & [label, pose] : {std::pair{"closing_pose", &fit.closing_pose},
        std::pair{"historical_pose", &fit.historical_pose}, std::pair{"reference_pose", &fit.reference_pose}})
    {
      if (*pose) {
        Object value(row.field(label));
        frame(value, **pose);
      }
    }
    if (fit.returned_count) {
      row.put("fitted_centre_nav", xyz_array(fit.fitted_centre));
      row.put("fitted_nav_to_camera", rotation(fit.fitted_rotation));
      row.put("fitted_opencv_translation", xyz_array(fit.fitted_cv_translation));
    }
    if (fit.accepted) {
      Vec supported = fit.fitted_centre - fit.closing_pose->centre;
      Vec measurement = fit.reference_pose->centre - fit.fitted_centre;
      row.put("supported_xy_nav", std::vector<double>{supported[0], supported[1]});
      row.put("update_z", fit.update_z);
      Vec supported_centre = fit.fitted_centre;
      if (!fit.update_z) { supported_centre[2] = fit.closing_pose->centre[2]; }
      row.put("supported_projection_centre_nav", xyz_array(supported_centre));
      row.put("closing_to_reference_translation_nav", xyz_array(measurement));
    }
    row.put("Q_C", fit.qc);
    row.put("G_C", fit.gc);
    row.put("R_G", fit.rg);
    row.put("R_P", fit.rp);
    row.put("R_C", fit.rc);
    row.put("common_projection_count", fit.common);
    row.put("conditioning_rank", fit.rank);
    row.put("condition_number", fit.condition);
    row.put("returned_count", fit.returned_count);
    row.put("scored_count", fit.scored_count);
    row.put("scored_offsets", fit.scored_offsets);
    row.put("input_count", fit.total_input);
    row.put("complete", fit.total_input == fit.input.size());
    auto & input = row.field("input");
    input << '[';
    for (std::size_t i = 0; i < fit.input.size(); ++i) {
      if (i) { input << ','; }
      const auto & p = fit.input[i];
      Object pair(input);
      pair.put("landmark", p.landmark);
      pair.put("raw_uv", std::vector<double>{p.raw.x, p.raw.y});
      pair.put("solver_uv", std::vector<float>{p.solver_uv.x, p.solver_uv.y});
      pair.put("solver_xyz", std::vector<float>{p.solver_xyz.x, p.solver_xyz.y, p.solver_xyz.z});
      pair.put("xyz_at_verification", xyz_array(p.xyz_at_verification));
    }
    input << ']';
  });
}

void Run::write_common(const Common & p)
{
  incomplete_common_ += !p.complete;
  record("common_geometry", [&](Object & row) {
    context(row, p.state);
    row.put("extraction", p.newest_event);
    row.put("fits", p.events);
    row.put("current_fit_in_window", p.retained_new_fit);
    row.put("retired_window_records", p.retired);
    row.put("overflow_evicted", p.overflow_evicted);
    row.put("multi_candidate", p.multi_candidate);
    row.put("distinct_closings", p.distinct_closings);
    row.put("retained_candidate_count", p.events.size());
    row.put("unique_landmark_count", p.landmarks.size());
    {
      auto & per = row.field("candidates_per_closing");
      per << '[';
      const char * sep = "";
      for (const auto & [closing, count] : p.candidates_per_closing) {
        per << sep;
        sep = ",";
        Object value(per);
        value.put("closing", closing);
        value.put("candidates", count);
      }
      per << ']';
    }
    row.put("missing_frames", p.missing_frames);
    row.put("complete", p.complete);
    row.put("map_lock_wait_ns", p.lock_wait_ns);
    row.put("selective_copy_ns", p.copy_ns);
    {
      // Chronological retention metadata for drift/time-distance reconstruction without
      // coupling to representative ranking or consensus maturity.
      auto & retained = row.field("retained_candidates");
      retained << '[';
      const char * sep = "";
      for (const auto & e : p.retained) {
        retained << sep;
        sep = ",";
        Object value(retained);
        value.put("fit", e.fit);
        value.put("closing", e.closing);
        value.put("historical", e.historical);
        value.put("reference", e.reference);
        value.put("ordinal", e.ordinal);
        value.put("finish_ns", e.finish_ns);
        value.put("source_time_ms", e.source_time_ms);
        if (e.closing_xy_nav) {
          value.put("closing_xy_nav",
            std::vector<double>{(*e.closing_xy_nav)[0], (*e.closing_xy_nav)[1]});
        }
        value.put("landmark_count", e.landmark_count);
        value.put("complete", e.complete);
      }
      retained << ']';
    }
    auto & frames = row.field("frames");
    frames << '[';
    const char * separator = "";
    for (const auto & f : p.frames) {
      frames << separator;
      separator = ",";
      Object value(frames);
      frame(value, f);
    }
    frames << ']';
    auto & landmarks = row.field("landmarks");
    landmarks << '[';
    separator = "";
    for (const auto & landmark : p.landmarks) {
      landmarks << separator;
      separator = ",";
      Object value(landmarks);
      value.put("landmark", landmark.id);
      value.put("xyz", landmark.xyz ? std::optional{xyz_array(*landmark.xyz)} : std::nullopt);
      value.put("status", landmark.status);
      value.put("owners_in_extraction", landmark.owners);
    }
    landmarks << ']';
    auto & visibility = row.field("visibility");
    visibility << '[';
    separator = "";
    for (const auto & [a, b, weight] : p.visibility) {
      visibility << separator;
      separator = ",";
      Object value(visibility);
      value.put("a", a);
      value.put("b", b);
      value.put("weight", weight);
    }
    visibility << ']';
  });
}

void Run::summary(uint64_t scheduler_drops, bool final)
{
  if (!final && records_ - last_checkpoint_ < 256) { return; }
  if (failed_) {
    if (final) {
      std::fprintf(stderr, "GSLAM consensus acquisition: records=%llu bytes=%llu dropped=%llu\n",
        static_cast<unsigned long long>(records_), static_cast<unsigned long long>(written_),
        static_cast<unsigned long long>(lost_.load()));
    }
    return;
  }
  last_checkpoint_ = records_;
  record(final ? "summary" : "checkpoint", [&](Object & row) {
    row.put("bytes_before_summary", written_);
    row.put("serialize_ns", serialize_ns_);
    row.put("file_output_ns", output_ns_);
    row.put("admission_peak", admission_peak_.load());
    row.put("recent_peak", recent_peak_.load());
    row.put("overflow_eviction_peak", overflow_peak_.load());
    row.put("multi_candidate_enabled", options_.multi_candidate);
    row.put("candidates_per_closing_limit", candidates_per_closing_limit);
    row.put("recent_candidate_limit", recent_candidate_limit);
    row.put("historical_descriptor_versions", descriptors_.size());
    row.put("descriptor_rows_missing_cumulative", descriptor_missing_);
    row.put("incomplete_fit_records", incomplete_fits_);
    row.put("incomplete_common_packets", incomplete_common_);
    row.put("scheduler_lost_trace_rows", scheduler_drops);
  });
}
}  // namespace gmap_consensus_acquisition
