"""Bounded-memory acquisition timestamp statistics."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional


@dataclass
class StreamTimingStats:
    topic: str
    count: int = 0
    first_stamp_ns: Optional[int] = None
    last_stamp_ns: Optional[int] = None
    backward_count: int = 0
    max_backward_delta_ns: int = 0
    duplicate_count: int = 0
    invalid_stamp_count: int = 0
    gap_count: int = 0
    max_gap_ns: int = 0
    _prev_stamp_ns: Optional[int] = field(default=None, repr=False)
    _interval_sum_ns: int = 0
    _interval_count: int = 0
    _interval_min_ns: Optional[int] = None
    _interval_max_ns: Optional[int] = None
    # Reservoir sample of intervals for approximate median (max 1000)
    _interval_samples: List[int] = field(default_factory=list)
    _reservoir_cap: int = 1000
    _recording_times_ns: List[int] = field(default_factory=list)
    _recording_cap: int = 20
    # acquisition_stamp - bag_record_time [ns]
    record_offset_first_ns: Optional[int] = field(default=None, repr=False)
    record_offset_last_ns: Optional[int] = field(default=None, repr=False)
    record_offset_min_ns: Optional[int] = field(default=None, repr=False)
    record_offset_max_ns: Optional[int] = field(default=None, repr=False)
    _offset_count: int = field(default=0, repr=False)
    _offset_mean: float = field(default=0.0, repr=False)
    _offset_m2: float = field(default=0.0, repr=False)
    _prev_record_ns: Optional[int] = field(default=None, repr=False)
    delta_timing_mismatch_count: int = 0
    max_delta_timing_error_ns: int = 0

    def observe(self, acq_stamp_ns: Optional[int], record_time_ns: Optional[int] = None) -> None:
        self.count += 1
        if record_time_ns is not None and len(self._recording_times_ns) < self._recording_cap:
            self._recording_times_ns.append(record_time_ns)

        if acq_stamp_ns is not None and record_time_ns is not None:
            off = int(record_time_ns) - int(acq_stamp_ns)
            if self.record_offset_first_ns is None:
                self.record_offset_first_ns = off
            self.record_offset_last_ns = off
            if self.record_offset_min_ns is None or off < self.record_offset_min_ns:
                self.record_offset_min_ns = off
            if self.record_offset_max_ns is None or off > self.record_offset_max_ns:
                self.record_offset_max_ns = off
            self._offset_count += 1
            delta = off - self._offset_mean
            self._offset_mean += delta / self._offset_count
            self._offset_m2 += delta * (off - self._offset_mean)

        if acq_stamp_ns is not None and record_time_ns is not None and self._prev_stamp_ns is not None:
            if self._prev_record_ns is not None:
                d_acq = int(acq_stamp_ns) - int(self._prev_stamp_ns)
                d_rec = int(record_time_ns) - int(self._prev_record_ns)
                err = abs(d_acq - d_rec)
                if err > int(5e6):  # 5 ms tolerance (transport jitter)
                    self.delta_timing_mismatch_count += 1
                    if err > self.max_delta_timing_error_ns:
                        self.max_delta_timing_error_ns = err

        if acq_stamp_ns is None:
            self.invalid_stamp_count += 1
            return
        if self.first_stamp_ns is None:
            self.first_stamp_ns = acq_stamp_ns
        self.last_stamp_ns = acq_stamp_ns

        if self._prev_stamp_ns is not None:
            if acq_stamp_ns < self._prev_stamp_ns:
                self.backward_count += 1
                bw = int(self._prev_stamp_ns) - int(acq_stamp_ns)
                if bw > self.max_backward_delta_ns:
                    self.max_backward_delta_ns = bw
            elif acq_stamp_ns == self._prev_stamp_ns:
                self.duplicate_count += 1
            else:
                dt = acq_stamp_ns - self._prev_stamp_ns
                self._interval_sum_ns += dt
                self._interval_count += 1
                if self._interval_min_ns is None or dt < self._interval_min_ns:
                    self._interval_min_ns = dt
                if self._interval_max_ns is None or dt > self._interval_max_ns:
                    self._interval_max_ns = dt
                if len(self._interval_samples) < self._reservoir_cap:
                    self._interval_samples.append(dt)
        self._prev_stamp_ns = acq_stamp_ns
        if record_time_ns is not None:
            self._prev_record_ns = int(record_time_ns)

    def note_gap(self, gap_ns: int, threshold_ns: int) -> None:
        if gap_ns > threshold_ns:
            self.gap_count += 1
            if gap_ns > self.max_gap_ns:
                self.max_gap_ns = gap_ns

    def mean_interval_ns(self) -> Optional[float]:
        if self._interval_count == 0:
            return None
        return self._interval_sum_ns / self._interval_count

    def mean_rate_hz(self) -> Optional[float]:
        m = self.mean_interval_ns()
        if m is None or m <= 0:
            return None
        return 1e9 / m

    def approximate_median_interval_ns(self) -> Optional[float]:
        if not self._interval_samples:
            return None
        s = sorted(self._interval_samples)
        return float(s[len(s) // 2])

    def duration_ns(self) -> Optional[int]:
        if self.first_stamp_ns is None or self.last_stamp_ns is None:
            return None
        return self.last_stamp_ns - self.first_stamp_ns

    def record_offset_stddev_ns(self) -> Optional[float]:
        if self._offset_count < 2:
            return None
        return math.sqrt(self._offset_m2 / (self._offset_count - 1))

    def to_dict(self) -> Dict[str, Any]:
        dur = self.duration_ns()
        return {
            "topic": self.topic,
            "message_count": self.count,
            "first_stamp_ns": self.first_stamp_ns,
            "last_stamp_ns": self.last_stamp_ns,
            "acquisition_duration_ns": dur,
            "mean_rate_hz": self.mean_rate_hz(),
            "mean_interval_ns": self.mean_interval_ns(),
            "approx_median_interval_ns": self.approximate_median_interval_ns(),
            "min_interval_ns": self._interval_min_ns,
            "max_interval_ns": self._interval_max_ns,
            "backward_timestamps": self.backward_count,
            "max_backward_delta_ns": self.max_backward_delta_ns,
            "duplicate_timestamps": self.duplicate_count,
            "invalid_stamps": self.invalid_stamp_count,
            "significant_gaps": self.gap_count,
            "max_gap_ns": self.max_gap_ns,
            "record_offset_first_ns": self.record_offset_first_ns,
            "record_offset_last_ns": self.record_offset_last_ns,
            "record_offset_min_ns": self.record_offset_min_ns,
            "record_offset_max_ns": self.record_offset_max_ns,
            "record_offset_mean_ns": self._offset_mean if self._offset_count else None,
            "record_offset_stddev_ns": self.record_offset_stddev_ns(),
            "record_offset_span_ns": (
                (self.record_offset_max_ns - self.record_offset_min_ns)
                if self.record_offset_min_ns is not None
                and self.record_offset_max_ns is not None
                else None
            ),
            "delta_timing_mismatch_count": self.delta_timing_mismatch_count,
            "max_delta_timing_error_ns": self.max_delta_timing_error_ns,
        }