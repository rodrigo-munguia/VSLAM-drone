#ifndef VMT_FRAME_DIAGNOSTICS_REPORTING_HPP
#define VMT_FRAME_DIAGNOSTICS_REPORTING_HPP

// Read-only per-frame JSON diagnostics for evaluation (VMT-IMPL-A8b).

#include "vmt_processor.hpp"

#include <cstdint>
#include <string>

namespace vmt
{

std::string build_frame_diagnostics_json(
  const FrameProcessResult & frame,
  std::uint64_t clock_resets);

}  // namespace vmt

#endif  // VMT_FRAME_DIAGNOSTICS_REPORTING_HPP