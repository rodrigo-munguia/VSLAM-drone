#ifndef NAM_VISUAL_FRAME_OBSERVATIONS_HPP
#define NAM_VISUAL_FRAME_OBSERVATIONS_HPP

// Frame-level validated mapped observations for VisualFrame EKF dispatch
// (NAM-A3.6b). nam_core only — no OpenCV / ROS types.

#include "landmark_index.hpp"
#include "timestamp.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace nam
{

enum class VisualAssociationSource : std::uint8_t
{
  MappedOpticalFlow = 0,
  AssistedOpticalFlow,
  DescriptorRecovery
};

enum class VisualObservationEligibility : std::uint8_t
{
  Eligible = 0,
  RejectedCandidateOnly,
  RejectedPredictedOnly,
  RejectedUnknownLandmark,
  RejectedRemovedLandmark,
  RejectedDuplicateLandmark,
  RejectedConflictingFeature,
  RejectedInvalidPixel,
  RejectedCalibrationMismatch,
  RejectedTimestampMismatch,
  RejectedTargetContaminated,
  RejectedMissingTargetMask,
  RejectedAlreadyDispatched
};

struct VisualObservation
{
  LandmarkId landmark_id{0};
  std::uint64_t track_id{0};
  double u{0.0};
  double v{0.0};
  VisualAssociationSource source = VisualAssociationSource::MappedOpticalFlow;
  VisualObservationEligibility eligibility =
    VisualObservationEligibility::Eligible;
};

struct VisualFrameObservations
{
  Timestamp acquisition_stamp{0};
  std::uint64_t frame_sequence{0};
  std::uint64_t calibration_generation{0};
  std::string camera_frame_identity;
  std::vector<VisualObservation> observations;

  // Diagnostics (not used for EKF admission).
  std::uint64_t rejected_count{0};
  bool frame_dispatched{false};
};

enum class VisualFrameCorrectionStatus : std::uint8_t
{
  Disabled = 0,
  EmptyOpportunity,
  CommitFailed,
  Applied,
  PartialApplied,
  Failed
};

struct VisualFrameCorrectionResult
{
  VisualFrameCorrectionStatus status = VisualFrameCorrectionStatus::Disabled;
  bool authoritative_commit{false};
  double commit_dt_seconds{0.0};
  std::uint32_t accepted_corrections{0};
  std::uint32_t rejected_observations{0};
  std::uint32_t gated_observations{0};
  std::uint32_t numerical_failures{0};
};

}  // namespace nam

#endif  // NAM_VISUAL_FRAME_OBSERVATIONS_HPP
