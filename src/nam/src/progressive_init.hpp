#ifndef NAM_PROGRESSIVE_INIT_HPP
#define NAM_PROGRESSIVE_INIT_HPP

// Progressive filtered landmark initialization (NAM-QA-A1, Policy B).
//
// Policy A promotes a candidate on its first eligible triangulation. Policy B
// filters repeated triangulations of the same candidate (parallax, and range
// along the fixed anchor bearing) and promotes only a stable estimate:
//   m_birth = c_a + rho_f * d_a

#include "camera_model.hpp"
#include "camera_pose_history.hpp"
#include "delayed_triangulation.hpp"
#include "timestamp.hpp"
#include "visual/track_id.hpp"

#include <armadillo>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace nam
{

struct ProgressiveInitConfig
{
  // NAM-QA baseline: Policy B (progressive) is the shipped default.
  bool Progressive_init_enable{true};  // Policy A when false
  int min_valid_estimates{3};
  double min_filter_span_s{0.25};
  double parallax_tau_s{0.35};
  double depth_tau_s{0.35};
  double min_filtered_parallax_rad{0.045};
  // EMA of |rho_raw - rho_f| / rho_f.
  double max_rel_depth_deviation{0.25};
  // Novelty vs the last accepted sample; either one suffices.
  double min_new_baseline_m{0.05};
  double min_new_parallax_rad{0.01};
  // Promotion is withheld while sig_d / rho_f exceeds this, where sig_d is the
  // birth depth stddev sigma_depth_m / max(sin(alpha_f), parallax_sin_floor).
  // R1 uses 5.0 (permissive); filtered parallax remains the primary gate.
  double max_rel_depth_uncertainty{5.0};

  // Shared with LandmarkInitializationConfig (copied by to_init_config()).
  double sigma_depth_m{1.0};
  double parallax_sin_floor{0.02};
  double min_depth_m{0.5};
  double max_depth_m{500.0};

  bool is_valid() const;
};

enum class ProgressiveInitStatus : std::uint8_t
{
  Accumulating = 0,      // more novel samples or time needed
  Ready,                 // promotion allowed
  RejectedInvalid,       // unusable sample, or filtered range out of bounds
  RejectedUnstable,      // relative depth deviation too large
  RejectedInsufficient   // filtered parallax / depth uncertainty not sufficient
};

struct ProgressiveInitRecord
{
  visual::TrackId track_id{};
  Timestamp anchor_stamp{};
  arma::vec::fixed<3> c_a = arma::vec::fixed<3>(arma::fill::zeros);  // camera center
  arma::vec::fixed<3> d_a = arma::vec::fixed<3>(arma::fill::zeros);  // unit world bearing
  double u_a{};
  double v_a{};
  std::uint64_t cal_gen{};
  bool initialized{false};
  double alpha_f{0.0};    // filtered parallax [rad]
  double rho_f{0.0};      // filtered range along d_a [m]
  double rel_dev_f{0.0};  // filtered relative depth deviation
  int valid_count{0};
  int consecutive_invalid{0};
  Timestamp first_valid{};
  Timestamp last_valid{};
  // Baseline / parallax of the last accepted view relative to the anchor. Not
  // the triangulation's own values: those stop growing once the anchor pose
  // leaves the bounded pose history, which would block novelty forever.
  double last_baseline_m{0.0};
  double last_parallax_rad{0.0};
  double last_rho_raw{0.0};
  double last_alpha_raw{0.0};
  arma::vec::fixed<3> last_m_tri = arma::vec::fixed<3>(arma::fill::zeros);
};

class ProgressiveInitBank
{
public:
  // A record is dropped after this many invalid samples in a row.
  static constexpr int kMaxConsecutiveInvalid = 8;

  void set_config(const ProgressiveInitConfig & config) { config_ = config; }
  const ProgressiveInitConfig & config() const { return config_; }

  void prune_to_active(const std::vector<visual::TrackId> & active);
  void erase(visual::TrackId id) { records_.erase(id); }
  void clear() { records_.clear(); }
  std::size_t size() const { return records_.size(); }

  // Feeds one eligible triangulation. `views` must be the list `tri` was
  // computed from. Samples without novelty leave the filters unchanged and
  // return the current readiness. Returns Ready only when promotion is allowed;
  // out_m_birth is written only then. out_rec is written whenever a record exists.
  ProgressiveInitStatus update(
    visual::TrackId id,
    const TriangulationResult & tri,
    const CameraPoseHistory & poses,
    const CameraModelConfig & camera,
    const std::vector<TriangulationView> & views,
    Timestamp now,
    arma::vec::fixed<3> * out_m_birth = nullptr,
    ProgressiveInitRecord * out_rec = nullptr);

  const ProgressiveInitRecord * find(visual::TrackId id) const;

private:
  ProgressiveInitStatus reject_sample(
    visual::TrackId id, ProgressiveInitRecord * out_rec);
  ProgressiveInitStatus evaluate(
    const ProgressiveInitRecord & rec, arma::vec::fixed<3> & m_birth) const;

  ProgressiveInitConfig config_{};
  std::unordered_map<visual::TrackId, ProgressiveInitRecord> records_;
};

}  // namespace nam

#endif  // NAM_PROGRESSIVE_INIT_HPP
