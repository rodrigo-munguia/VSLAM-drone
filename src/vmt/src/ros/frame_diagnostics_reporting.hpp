#ifndef VMT_FRAME_DIAGNOSTICS_REPORTING_HPP
#define VMT_FRAME_DIAGNOSTICS_REPORTING_HPP

// Read-only per-frame JSON diagnostics for evaluation (VMT-IMPL-A8b / A8b5).

#include "marker_track_manager.hpp"
#include "vmt_processor.hpp"

#include <cstdint>
#include <string>

namespace vmt
{

// Optional track bank pointer enables lifecycle / posterior snapshots (A8b5).
// Estimation behavior is unchanged; fields are diagnostic only.
std::string build_frame_diagnostics_json(
  const FrameProcessResult & frame,
  std::uint64_t clock_resets,
  const MarkerTrackManager * tracks = nullptr);

}  // namespace vmt

#endif  // VMT_FRAME_DIAGNOSTICS_REPORTING_HPP
