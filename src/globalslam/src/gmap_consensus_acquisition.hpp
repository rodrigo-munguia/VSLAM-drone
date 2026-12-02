#ifndef GMAP_CONSENSUS_ACQUISITION_HPP
#define GMAP_CONSENSUS_ACQUISITION_HPP

#include <array>
#include <deque>
#include <filesystem>
#include <map>
#include <string>
#include <utility>

#include "cloop_revisit_scheduler.hpp"
#include "globalslam_types.hpp"
#include "gmap_revisit_shadow_log.hpp"

namespace gmap_consensus_acquisition
{
constexpr std::size_t pair_limit = 512;
constexpr std::size_t recent_limit = 4;  // distinct closing KFs in the rolling window
constexpr std::size_t candidates_per_closing_limit = 12;  // > observed max 10 successful fits/KF
constexpr std::size_t recent_candidate_limit = 48;        // 4 closings × 12 candidates
constexpr std::size_t admission_limit = 256;
constexpr std::size_t original_local_pose_limit = 64;
constexpr std::size_t query_feature_limit = 4096;
constexpr std::size_t historical_row_limit = 2048;
constexpr std::size_t descriptor_dictionary_limit = 32768;
constexpr uint64_t output_limit_bytes = 256 * 1024 * 1024;
constexpr uint64_t ordinal_horizon = 8;
constexpr auto residence = std::chrono::seconds(30);

struct Options
{
  bool multi_candidate{false};
};

using Vec = arma::vec::fixed<3>;
using Rot = arma::mat::fixed<3, 3>;
using Object = gmap_revisit_shadow::Object;
using Clock = std::chrono::steady_clock;

inline uint64_t ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

struct Context
{
  uint64_t lifetime{}, generation{}, correction_epoch{}, sequence{};
  bool compatible(const Context & other) const
  {
    return lifetime == other.lifetime && generation == other.generation &&
           correction_epoch == other.correction_epoch;
  }
};

struct Frame
{
  uint64_t id{}, estimator_epoch{};
  slam_identity::UuidBytes session{};
  std::optional<long> image_ms;
  Vec centre{}, original_local_camera{}, camera_lever{};
  Rot rotation{}, body_to_camera{};
  std::optional<Vec> original_local_body;
  std::optional<Rot> original_nav_to_body;
  bool local_valid{};

  explicit Frame(const KEYFRAME & kf);
};

struct FitRow
{
  uint64_t landmark;
  cv::Point2d raw;
  cv::Point2f solver_uv;
  cv::Point3f solver_xyz;
  Vec xyz_at_verification;
};

struct Fit
{
  uint64_t id{}, ordinal{}, historical{}, reference{}, appearance{};
  Context seed;
  int image_width{}, image_height{};
  std::optional<Frame> closing_pose, historical_pose, reference_pose;
  std::vector<FitRow> input;
  std::vector<int> scored_offsets;
  std::array<double, 7> calibration{};
  std::size_t total_input{};
  int returned_count{}, scored_count{};
  bool accepted{}, gates_evaluated{}, update_z{};
  const char * reason{"not_attempted"};
  Vec fitted_centre{}, fitted_cv_translation{};
  Rot fitted_rotation{};
  double mean_px{}, d_xy{}, radius_m{}, xy_gate_m{}, mean_px_limit{};
  std::optional<double> qc, gc, rg, rp, rc, condition;
  std::optional<int> rank;
  std::size_t common{};
  uint64_t start_ns{}, finish_ns{}, diagnostic_ns{};
  bool defer_diagnostics{};
};

struct Evidence
{
  uint64_t event{}, ordinal{}, closing{}, historical{}, reference{};
  Context seed;
  uint64_t finish_ns{};
  std::optional<long> source_time_ms;
  std::optional<std::array<double, 2>> closing_xy_nav;
  std::vector<uint64_t> landmarks;
  bool complete{};
};

struct CommonLandmark
{
  uint64_t id;
  std::optional<Vec> xyz;
  std::vector<uint64_t> owners;
  const char * status{"missing_or_culled_id"};
};

struct RetainedCandidate
{
  uint64_t fit{}, closing{}, historical{}, reference{}, ordinal{}, finish_ns{};
  std::optional<long> source_time_ms;
  std::optional<std::array<double, 2>> closing_xy_nav;
  std::size_t landmark_count{};
  bool complete{};
};

struct Common
{
  uint64_t newest_event{};
  Context state;
  std::vector<uint64_t> events, missing_frames;
  std::vector<Frame> frames;
  std::vector<CommonLandmark> landmarks;
  std::vector<std::tuple<uint64_t, uint64_t, double>> visibility;
  std::vector<std::pair<uint64_t, std::size_t>> candidates_per_closing;
  std::vector<RetainedCandidate> retained;
  bool complete{}, retained_new_fit{}, pending_local_sync{}, multi_candidate{};
  uint64_t retired{}, overflow_evicted{}, lock_wait_ns{}, copy_ns{};
  std::size_t distinct_closings{};
};

void extract_geometry(const GLOBAL_MAP & map, const std::deque<Evidence> & evidence, Common & out,
  bool allow_survivors = false);

struct Admission
{
  Context state;
  uint64_t ordinal;
  std::optional<Frame> frame;
  const char * reason;
  std::array<double, 7> calibration{};
};

class Run
{
public:
  explicit Run(const std::filesystem::path & path, uint64_t byte_limit = output_limit_bytes,
    Options options = {});

  // Admission, invalidation, recent-window assembly and queue draining are called
  // under the existing authoritative mutex. Neither path performs file output.
  void remember_original(const KEYFRAME & frame);
  void attach_original(Frame & frame) const;
  void admit(Admission admission);
  void invalidate(Context current, const char * reason);
  std::deque<Admission> drain() { return std::exchange(admissions_, {}); }
  Common common(const GLOBAL_MAP & map, const Fit & fit, Context context, uint64_t live_ordinal);
  uint64_t next_id() noexcept { return ++serial_; }
  bool multi_candidate() const noexcept { return options_.multi_candidate; }
  std::size_t retained_candidates() const noexcept { return recent_.size(); }

  // These methods run on CLOOP after authoritative unlock, or after workers join.
  void write_admission(const Admission & admission);
  uint64_t query(uint64_t closing, uint64_t ordinal, Context context,
    const std::vector<cv::KeyPoint> & points, const cv::Mat & descriptors);
  void appearance(uint64_t id, uint64_t closing, uint64_t historical, uint64_t reference,
    uint64_t ordinal, Context context, bool broad, uint64_t query_id, const cv::Mat & descriptors,
    const std::vector<LandmarkId> & owners, const std::vector<cv::DMatch> & matches,
    std::size_t usable, bool retained_threshold, uint64_t matcher_ns, uint64_t descriptor_copy_ns);
  void write_fit(const Fit & fit, const char * terminal);
  void write_common(const Common & packet);
  void summary(uint64_t scheduler_drops, bool final = true);
  void loss() noexcept { ++lost_; }

  template<typename Render>
  bool record(const char * stage, Render render) noexcept
  {
    if (failed_) {
      loss();
      return false;
    }
    try {
      const auto started = ns();
      std::ostringstream line;
      line.imbue(std::locale::classic());
      line << std::setprecision(17);
      {
        Object row(line);
        row.put("schema", 1);
        row.put("stage", stage);
        row.put("record", records_ + 1);
        row.put("steady_ns", started);
        row.put("dropped_records", lost_.load());
        render(row);
      }
      line << '\n';
      const auto bytes = std::move(line).str();
      const auto encoded = ns();
      serialize_ns_ += encoded - started;
      if (written_ + bytes.size() > byte_limit_) {
        fail("byte limit reached");
        return false;
      }
      output_ << bytes;
      output_.flush();
      if (!output_) {
        fail("output failed", true);
        return false;
      }
      output_ns_ += ns() - encoded;
      written_ += bytes.size();
      ++records_;
      return true;
    } catch (...) {
      loss();
      return false;
    }
  }

private:
  void fail(const char * reason, bool repair_tail = false) noexcept;
  void retire_incompatible(Context current, uint64_t live_ordinal, uint64_t now_ns, Common & out);
  void trim_closing_overflow(uint64_t closing, Common & out);
  void trim_window_to_closing_limit(Common & out);
  void annotate_window(Common & out) const;
  std::filesystem::path path_;
  Options options_{};
  std::ofstream output_;
  uint64_t byte_limit_, serial_{0}, written_{0}, records_{0}, serialize_ns_{0}, output_ns_{0};
  bool failed_{false};
  uint64_t last_checkpoint_{0};
  std::atomic<uint64_t> lost_{0};
  std::deque<Admission> admissions_;
  std::deque<Frame> original_local_poses_;
  std::deque<Evidence> recent_;
  std::atomic<std::size_t> admission_peak_{0}, recent_peak_{0}, overflow_peak_{0};
  using DescriptorKey = std::tuple<uint64_t, uint64_t, std::string>;
  std::map<DescriptorKey, uint64_t> descriptors_;
  uint64_t descriptor_missing_{0}, incomplete_fits_{0}, incomplete_common_{0};
};
}  // namespace gmap_consensus_acquisition

#endif
