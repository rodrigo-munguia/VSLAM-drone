"""Pure helpers for VMT benchmark marker-activity visualization (A8b4)."""

from __future__ import annotations

from dataclasses import dataclass


ACTIVITY_ACCEPTED = "accepted"
ACTIVITY_REJECTED = "rejected"


@dataclass
class MarkerActivity:
    """Per-marker observation activity (distinct from Tentative/Confirmed)."""

    state: str
    stamp_ns: int
    expire_ns: int
    position: tuple[float, float, float] | None = None


def activity_expire_ns(stamp_ns: int, duration_s: float) -> int:
    return int(stamp_ns) + int(round(float(duration_s) * 1e9))


def update_activities_from_observations(
    activities: dict[int, MarkerActivity],
    *,
    stamp_ns: int,
    observations: list[dict],
    duration_s: float,
    positions: dict[int, tuple[float, float, float]] | None = None,
) -> None:
    """Refresh activity from one frame_diagnostics observations list.

    Only decoded observations update activity. Retained Detection3D republishes
    must not call this without a corresponding observation entry.
    """
    expire = activity_expire_ns(stamp_ns, duration_s)
    for op in observations:
        mid = int(op.get("id", -1))
        if mid < 0:
            continue
        state = ACTIVITY_ACCEPTED if op.get("accepted") else ACTIVITY_REJECTED
        pos = None if positions is None else positions.get(mid)
        prev = activities.get(mid)
        if prev is not None and pos is None:
            pos = prev.position
        activities[mid] = MarkerActivity(
            state=state, stamp_ns=int(stamp_ns), expire_ns=expire, position=pos)


def prune_expired(
    activities: dict[int, MarkerActivity], now_ns: int
) -> list[int]:
    """Remove expired entries; return removed marker ids."""
    dead = [mid for mid, act in activities.items() if int(now_ns) >= act.expire_ns]
    for mid in dead:
        del activities[mid]
    return dead


def clear_activities(activities: dict[int, MarkerActivity]) -> None:
    activities.clear()


def recent_path_prune(
    samples: list[tuple[int, object]],
    *,
    now_ns: int,
    history_s: float,
) -> list[tuple[int, object]]:
    """Keep samples within ``history_s`` of ``now_ns`` (sim-time stamps)."""
    cutoff = int(now_ns) - int(round(float(history_s) * 1e9))
    return [(t, p) for t, p in samples if int(t) >= cutoff]


def stamp_went_backward(prev_ns: int | None, stamp_ns: int) -> bool:
    if prev_ns is None:
        return False
    return int(stamp_ns) + 1_000_000 < int(prev_ns)  # >1 ms rewind
