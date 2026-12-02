#ifndef CLOOP_CONSENSUS_SHADOW_HPP
#define CLOOP_CONSENSUS_SHADOW_HPP

#include "gmap_consensus_acquisition.hpp"
#include "gmap_loop_proposal.hpp"
#include "gmap_revisit_shadow_geometry.hpp"

#include <set>
#include <stdexcept>
#include <string>

namespace cloop_consensus_shadow
{
namespace acq = gmap_consensus_acquisition;
namespace geo = gmap_revisit_shadow;
using acq::Context;
using acq::Fit;
using acq::Common;
using geo::Pose;
using geo::Vec;

constexpr std::size_t support_limit = 4;
constexpr std::size_t episodes_limit = 4;
constexpr std::size_t pending_limit = 8;
// C0 diagnostic absolute pixel-equivalent agreement (A3a reference).
constexpr double agreement_px = 1.;
constexpr double significance_px = 1.;
// C1 principal relative vector agreement (A3b.1 provisional, uncalibrated).
constexpr double tau_rel = 0.50;
// Physical near-zero floor for relative agreement (metres); distinct from numerical epsilon.
constexpr double epsilon_mag = 0.05;
// C2 agreement-only diagnostic references.
constexpr double tau_angle_deg = 30.;
constexpr double tau_ratio = 0.67;

/** Startup-selectable consensus agreement policy (A5d). Default remains relative. */
enum class AgreementMode {
  Relative = 0,
  DirectionMedian = 1,  // Family C: pairwise direction + subset median-relative magnitude
};

struct AgreementConfig
{
  AgreementMode mode{AgreementMode::Relative};
  double tau_rel{cloop_consensus_shadow::tau_rel};
  double theta_max_deg{25.0};      // Family C experimental reference (A5c.1)
  double magnitude_factor{3.0};    // k in 1/k <= m_i/m_med <= k
  const char * mode_name() const
  {
    return mode == AgreementMode::DirectionMedian ? "direction_median" : "relative";
  }
  void validate() const
  {
    if (!(tau_rel > 0. && tau_rel <= 2.)) {
      throw std::invalid_argument("Consensus_agreement tau_rel out of range");
    }
    if (!(theta_max_deg > 0. && theta_max_deg <= 180.)) {
      throw std::invalid_argument("Consensus_direction_max_deg out of range");
    }
    if (!(magnitude_factor >= 1. && magnitude_factor <= 10.)) {
      throw std::invalid_argument("Consensus_magnitude_factor out of range");
    }
  }
};

struct Model
{
  uint64_t id{}, closing{}, historical{}, reference{};
  Pose current{}, fitted{};
  std::array<double, 7> calibration{};
  std::vector<geo::Pair> fixed;
  std::set<uint64_t> input_ids, tracks;
  std::map<uint64_t, std::vector<uint64_t>> owners;
  int width{}, height{}, rank{};
  double fraction{}, condition{geo::missing}, rp{geo::missing}, scale{geo::missing};
  double spread_px{geo::missing}, depth{geo::missing};
  const char * refresh{"unavailable"};
  Vec innovation() const;
};

struct Transfer
{
  std::size_t count{}, invalid_before{}, invalid_after{}, bad_depth_after{};
  double j0{geo::missing}, j1{geo::missing}, gain{geo::missing};
  double rg{geo::missing}, rc{geo::missing};
};

struct Link
{
  unsigned shared{}, owned_a{}, owned_b{};
  double weight{geo::missing};
  const char * reason{"unavailable"};
  bool compatible{};
};

struct Cost
{
  uint64_t retention{}, preliminary{}, snapshot{}, lock_wait{}, fresh{}, pnp{}, compatibility{},
    enumerate{}, transfer{}, diversity{}, significance{}, ranking{}, lifecycle{}, total{};
  unsigned refits{};
};

struct PairResult
{
  unsigned source{}, target{};
  Link link;
  double disagreement{geo::missing};  // absolute pixel-equivalent (C0)
  double d_rel{geo::missing};
  double theta_deg{geo::missing};
  double r_ratio{geo::missing};
  double mag_source{geo::missing};
  double mag_target{geo::missing};
  const char * near_zero{"invalid"};
  bool agrees_absolute{};
  bool agrees_relative{};
  bool agrees_direction_magnitude{};  // C2 diagnostic
  Transfer all, disjoint;
};

struct Hypothesis
{
  unsigned source{};
  std::vector<unsigned> members;
  std::size_t unique_tracks{}, shared_tracks{}, histories{};
  double gain{geo::missing}, max_dispersion{}, median_progression{}, overlap{geo::missing};
  double medoid_score{geo::missing};
  std::array<double, 5> metrics{geo::missing,geo::missing,geo::missing,geo::missing,geo::missing};
  std::array<double, 5> selected_metrics{geo::missing,geo::missing,geo::missing,geo::missing,geo::missing};
  bool significant{};
  bool selected_significant{};
  bool transfer_eligible{};
  const char * lane{"absolute"};
};

struct Decision
{
  unsigned minimum{};
  const char * state{"insufficient_support"};
  const char * lane{"relative"};
  std::optional<unsigned> source;
  std::vector<unsigned> members;
  // Q_C, G_C, R_G, R_P, R_C for the support-set aggregate.
  std::array<double, 5> metrics{geo::missing,geo::missing,geo::missing,geo::missing,geo::missing};
  // Selected-correction significance.
  std::array<double, 5> selected_metrics{geo::missing,geo::missing,geo::missing,geo::missing,geo::missing};
  double medoid_score{geo::missing};
  std::optional<unsigned> unconstrained_medoid;
  const char * nomination{"none"};
  const char * exclusion{"none"};
};

struct Score
{
  std::vector<PairResult> pairs;
  std::vector<std::vector<unsigned>> groups;
  std::vector<std::vector<Hypothesis>> supports;           // principal C1 hypotheses
  std::vector<std::vector<Hypothesis>> absolute_supports;   // C0 comparison
  std::vector<std::array<Decision, 3>> decisions;           // principal C1
  std::vector<std::array<Decision, 3>> absolute_decisions;  // C0 comparison
};

struct RelativeMetrics
{
  double d_rel{geo::missing};
  double theta_deg{geo::missing};
  double r_ratio{geo::missing};
  double mag_a{geo::missing};
  double mag_b{geo::missing};
  const char * near_zero{"invalid"};
  bool agrees{false};
  bool agrees_direction_magnitude{false};
};

void describe(Model & model);
double agreement(const Model & a, const Model & b);
RelativeMetrics relative_metrics(
  const Model & a, const Model & b, const AgreementConfig & config = {});
/** Subset-specific median-relative magnitude consistency (Family C). */
bool magnitude_consistent(
  const std::vector<Model> & models, const std::vector<unsigned> & members,
  double magnitude_factor, double * median_out = nullptr);
Link relationship(const Model & a, const Model & b, const Common & packet);
Transfer transfer(const Model & target, const Vec & delta, const std::set<uint64_t> * exclude = nullptr);
Score score(
  const std::vector<Model> & models, const Common & packet, Cost & cost,
  const AgreementConfig & config = {});

/** Production-compatible coherent refresh of one native fit against a common packet.
 *  Diagnostic multi-candidate replay uses this for selected and non-selected alternatives. */
Model refresh_fit(const Fit & fit, const Common & packet, Cost & cost, bool always = false);

/** Compact operational nomination for principal min-support-3 C1 maturity. */
struct OperationalNomination
{
  bool eligible{false};
  const char * reason{"insufficient_support"};
  uint64_t fit_id{};
  uint64_t closing{};
  uint64_t historical{};
  uint64_t reference{};
  uint64_t episode{};
  unsigned support_count{};
  std::vector<uint64_t> supporting_closings;
  std::vector<unsigned> members;
  unsigned source{};
  Vec authorized_innovation{};
  Vec fitted_centre{};
  Vec current_centre{};
  Vec t_ref{};
  Vec p_L_original{};
  bool local_valid{};
  Context seed{};
  Fit fit{};
  Model model{};
  Decision decision{};
};

/** Construct an existing native visual LoopProposal from a consensus nomination. */
gmap_loop::LoopProposal build_operational_proposal(
  const OperationalNomination & nomination, uint64_t proposal_id);

class Shadow
{
public:
  explicit Shadow(const char * directory = nullptr, AgreementConfig config = {});
  const AgreementConfig & agreement_config() const { return agreement_; }
  void enqueue(Fit && fit, uint64_t proposal, const char * dispatch);
  bool has_pending() const { return !pending_.empty(); }
  bool active() const { return !pending_.empty() || !retained_.empty() || !episodes_.empty(); }
  bool prepare(Context state, uint64_t ordinal, uint64_t now, bool always = false);
  const std::deque<acq::Evidence> & request() const { return requested_; }
  void evaluate(Common packet, bool always = false, bool recheck_boundary = false);
  void confirm(Context state);
  uint64_t dropped() const { return dropped_; }
  unsigned evaluations() const { return evaluations_; }
  unsigned refits() const { return refits_; }
  bool report_output_failure()
  {
    if (!output_failed_ || warned_output_failure_) { return false; }
    warned_output_failure_=true;
    return true;
  }
  std::size_t size() const { return retained_.size(); }
  const Score & latest() const { return latest_; }
  const std::vector<Model> & models() const { return models_; }
  std::size_t episodes_started() const { return next_episode_; }

  /** Principal operational lane: C1 relative, minimum distinct support 3. */
  OperationalNomination operational_nomination(unsigned minimum_support = 3) const;
  /** Record a successful operational submit to suppress duplicate resubmission. */
  void note_operational_submit(const OperationalNomination & nomination);
  /** Record an authoritative rejection of the last submitted nomination. */
  void note_operational_rejection(const char * reason);
  bool operational_submit_suppressed(const OperationalNomination & nomination) const;
  const char * last_operational_outcome() const { return last_operational_outcome_; }

private:
  struct OperationalAttempt {
    uint64_t fit_id{};
    uint64_t closing{};
    uint64_t epoch{};
    uint64_t lifetime{};
    uint64_t generation{};
    std::vector<uint64_t> support;
    bool rejected{};
  };
  bool same_attempt(const OperationalAttempt & a, const OperationalNomination & n) const;
  struct Entry { Fit fit; uint64_t proposal; const char * dispatch; };
  struct Episode {
    uint64_t id{}, ordinal{}, time{};
    std::set<uint64_t> history, tracks;
    struct Maturity {
      uint64_t representative{};
      bool mature{}, ever_mature{};
      Vec vector{};
      double scale{};
    };
    std::array<Maturity,3> maturity{};
  };
  void event(const char * stage, const std::function<void(geo::Object &)> & report) noexcept;
  void boundary(Context state);
  void lifecycle(const Common & packet);
  std::deque<Entry> pending_, retained_;
  std::deque<acq::Evidence> requested_;
  std::deque<Episode> episodes_;
  std::optional<Context> context_;
  uint64_t next_fit_{0}, next_episode_{0}, ordinal_{0}, now_{0}, dropped_{0}, bytes_{0};
  bool output_failed_{false}, retry_{false};
  bool warned_output_failure_{false};
  unsigned evaluations_{0}, refits_{0};
  Cost cost_;
  Score latest_;
  std::vector<Model> models_;
  std::optional<Common> completed_;
  std::ofstream output_;
  uint64_t sink_ns_{0}, render_ns_{0}, eval_start_{0};
  uint64_t prepare_sink_ns_{0}, prepare_render_ns_{0};
  std::optional<OperationalAttempt> last_operational_;
  const char * last_operational_outcome_{"none"};
  AgreementConfig agreement_{};
};

}  // namespace cloop_consensus_shadow
#endif
