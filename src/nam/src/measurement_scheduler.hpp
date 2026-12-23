#ifndef NAM_MEASUREMENT_SCHEDULER_HPP
#define NAM_MEASUREMENT_SCHEDULER_HPP

// Phase-preserving per-modality measurement frequency selection (NAM-A2a.6b1b).
//
// Acquisition-time only — no wall-clock, ROS clock, or payload dependence.
// Configured frequency is a nominal maximum average selection rate, not a
// strict minimum interval and not the native sensor rate.
//
// Finite f > 0: period T = 1/f rounded to nearest integer nanosecond
// (llround). Non-integer-nanosecond periods therefore introduce a small
// frequency approximation; the integer-ns implementation is retained.
// Eligible epochs: anchor + k*T. Select first chronological sample with
// stamp >= next_eligible, then advance by whole periods until
// next_eligible > t_sel (NOT t_sel + T).
//
// f == 0: explicit unlimited mode — all otherwise eligible stamps pass
// frequency selection (no period arithmetic; no division by zero).
//
// Skipped samples do not consume a schedule slot. Invalid payload before
// selection must not call select(). Selected-then-gated attempts do consume
// the opportunity (caller invokes select before correction).

#include "timestamp.hpp"

#include <cmath>
#include <cstdint>

namespace nam
{

class MeasurementScheduler
{
public:
  MeasurementScheduler() = default;

  // frequency_hz == 0 → unlimited. frequency_hz > 0 finite and representable
  // as a positive ns period → limited. Returns false if unsupported.
  bool configure(double frequency_hz);

  // Anchor at initialization epoch. first_ordinary_after_init (limited only):
  // next_eligible = init + period so init-epoch observations are not re-fused.
  // Unlimited: next_eligible = init_epoch.
  void reset(Timestamp init_epoch, bool first_ordinary_after_init = true);

  bool is_configured() const { return configured_; }

  bool is_unlimited() const { return configured_ && unlimited_; }

  Timestamp next_eligible() const { return next_eligible_; }

  Timestamp period_ns() const { return period_ns_; }

  double frequency_hz() const { return frequency_hz_; }

  // True if this stamp may be selected under the current schedule.
  bool is_eligible(Timestamp stamp) const;

  // Select sample at stamp (must be eligible). Advances limited schedule.
  // Unlimited: no phase advance. Returns false if not configured / ineligible.
  bool select(Timestamp stamp);

  // Test-only naive policy: next = selected + period (exposes phase drift).
  static Timestamp naive_next_after(Timestamp selected, Timestamp period_ns);

private:
  bool configured_ = false;
  bool unlimited_ = false;
  double frequency_hz_ = 0.0;
  Timestamp period_ns_ = 0;
  Timestamp next_eligible_ = 0;
  Timestamp anchor_ = 0;
};

// Compatibility alias for A2a.6b1 naming.
using AttitudeScheduler = MeasurementScheduler;

}  // namespace nam

#endif  // NAM_MEASUREMENT_SCHEDULER_HPP
