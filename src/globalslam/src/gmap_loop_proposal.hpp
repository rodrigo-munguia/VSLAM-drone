/**
 * GSLAM-MAP-ARCH-M7.4: production loop proposal + outcome contract.
 * Owned payload; no raw pointers / storage indices / OpenCV Mats.
 */
#ifndef GMAP_LOOP_PROPOSAL_HPP
#define GMAP_LOOP_PROPOSAL_HPP

#include <cstdint>
#include <string>
#include <vector>
#include <optional>

#include <armadillo>
#include <opencv2/core.hpp>

#include "../../common/landmark_id.hpp"
#include "../../common/keyframe_types.hpp"

namespace gmap_loop
{

enum class Kind : uint8_t
{
  Visual = 0,
  Tag = 1,
};

enum class ProposalState : uint8_t
{
  Submitted = 0,
  DeferredPendingEndpoint = 1,
  Processing = 2,
  Rejected = 3,
  CorrectionFailed = 4,
  GlobalCommitted = 5,
  LocalSyncPending = 6,
  LocalSyncApplied = 7,
  LocalSyncNotApplied = 8,
  LocalSyncUnknown = 9,
  ConsolidationStaged,
  ConsolidationCommitted,
  ConsolidationNoChange,
  ConsolidationRejectedObsolete,
  ConsolidationRejectedGeometry,
  ConsolidationFailed,
};

inline const char * state_name(ProposalState s)
{
  switch (s) {
    case ProposalState::Submitted: return "submitted";
    case ProposalState::DeferredPendingEndpoint: return "deferred_pending_endpoint";
    case ProposalState::Processing: return "processing";
    case ProposalState::Rejected: return "rejected";
    case ProposalState::CorrectionFailed: return "correction_failed";
    case ProposalState::GlobalCommitted: return "global_committed";
    case ProposalState::LocalSyncPending: return "local_sync_pending";
    case ProposalState::LocalSyncApplied: return "local_sync_applied";
    case ProposalState::LocalSyncNotApplied: return "local_sync_not_applied";
    case ProposalState::LocalSyncUnknown: return "local_sync_unknown";
    case ProposalState::ConsolidationStaged: return "consolidation_staged";
    case ProposalState::ConsolidationCommitted: return "consolidation_committed";
    case ProposalState::ConsolidationNoChange: return "consolidation_no_change";
    case ProposalState::ConsolidationRejectedObsolete: return "consolidation_rejected_obsolete";
    case ProposalState::ConsolidationRejectedGeometry: return "consolidation_rejected_geometry";
    case ProposalState::ConsolidationFailed: return "consolidation_failed";
  }
  return "unknown";
}

/** OpenCV's returned orientation and inlier-list provenance. */
struct VisualFit
{
  arma::mat::fixed<3, 3> nav_to_camera;
  std::size_t input_count{0};
  std::size_t ransac_count{0};
  std::size_t scored_count{0};
  double mean_px{0};
};

struct LoopProposal
{
  uint64_t proposal_id{0};
  uint64_t map_lifetime{0};
  uint64_t correction_epoch{0};

  uint64_t closing_keyframe_id{0};
  uint64_t pose_graph_ref_keyframe_id{0};
  /** -1 when absent (e.g. tag loop). */
  int64_t matched_historical_keyframe_id{-1};

  /**
   * M7.7.2: closing-query sync generation at detection. Reject if Local sync
   * apply advanced the generation before authoritative consume.
   */
  uint64_t closing_query_generation{0};

  arma::vec::fixed<3> pnp_C_nav{};
  arma::vec::fixed<3> p_L_original{};
  /** Coherent: t_ref_at_verification − pnp_C_nav (same verification epoch). */
  arma::vec::fixed<3> t_loop{};
  arma::vec::fixed<3> t_ref_at_verification{};

  std::vector<LandmarkId> inlier_landmark_ids;
  std::vector<cv::Point2d> inlier_uvs;  // distorted image UVs (pairing preserved)
  std::vector<arma::vec::fixed<3>> inlier_xyz_at_verification;

  std::optional<VisualFit> visual_fit;
  std::optional<uint64_t> detection_map_sequence;
  std::optional<double> detection_direct_weight;
  std::optional<uint64_t> detection_attempt;

  Kind kind{Kind::Visual};
  std::string source_label{"visual_loop"};

  /** Closing KF snapshot for deferred admission / same-KF identity checks. */
  KEYFRAME closing_kf{};

  /**
   * Compact CLOOP consensus authorization (A4a). Present only for operational
   * consensus proposals. Authoritative revalidation must preserve relative
   * agreement with authorized_innovation_xy or reject for reconsideration.
   */
  struct ConsensusAuthorization
  {
    uint64_t fit_id{0};
    uint64_t selected_closing{0};
    std::vector<uint64_t> supporting_closings;
    arma::vec::fixed<3> authorized_innovation_xy{};
    arma::vec::fixed<3> authorized_pnp_C_nav{};
    double tau_rel{0.50};
    double epsilon_mag_m{0.05};
    uint64_t correction_epoch{0};
    uint64_t map_lifetime{0};
    uint64_t closing_query_generation{0};
  };
  std::optional<ConsensusAuthorization> consensus_authorization;
};

struct ProposalOutcome
{
  uint64_t proposal_id{0};
  ProposalState state{ProposalState::Rejected};
  std::string reason;
  arma::vec::fixed<3> delta_L{};
  arma::vec::fixed<3> p_G_final_closing{};
  bool match_ba_refine_ran{false};
};

/** Geometry comparison tolerances (M7.2 design). */
struct RevalidationTolerances
{
  double common_translation_tol_m{1e-3};
  double position_tol_m{1e-3};
};

enum class RevalidationDecision : uint8_t
{
  ReuseCoherent = 0,
  CommonTranslationReuse = 1,
  RequireRepnp = 2,
  Reject = 3,
};

inline const char * revalidation_name(RevalidationDecision d)
{
  switch (d) {
    case RevalidationDecision::ReuseCoherent: return "reuse_coherent";
    case RevalidationDecision::CommonTranslationReuse: return "common_translation";
    case RevalidationDecision::RequireRepnp: return "require_repnp";
    case RevalidationDecision::Reject: return "reject";
  }
  return "unknown";
}

}  // namespace gmap_loop

#endif
