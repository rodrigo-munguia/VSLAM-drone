"""Geographical lookahead guidance for one finite, continuous fixed-wing path."""

from __future__ import annotations

from dataclasses import dataclass, replace
from math import acos, atan, atan2, cos, dist, hypot, isclose, isfinite, pi, radians, sin, tan, tau
from typing import Literal

from .environmental_wind import CALM, PROGRESS_FLOOR_MPS, ConstantWind, wind_triangle
from .fixed_wing_model import (
    GRAVITY, MAX_CRUISE, MIN_CRUISE, Command, Config, Snapshot, State, observe,
)
from .mission_contract import Diagnostic, ExecutionProfile
from .mission_geometry import Arc, CompiledMission, Path, Projection, Segment


Status = Literal["active", "complete", "failed"]
XYZ = tuple[float, float, float]


class GuidanceError(ValueError):
    """Preflight or initialization failure with a source-aware diagnostic."""

    def __init__(self, diagnostic: Diagnostic):
        self.diagnostic = diagnostic
        super().__init__(f"{diagnostic.code} at {diagnostic.path}: {diagnostic.message}")


@dataclass(frozen=True)
class GuidanceConfig:
    """Research guidance limits in SI units; angular values use radians."""

    lookahead_s: float = 2.8
    altitude_response_s: float = 3.0
    bank_reserve: float = radians(2.0)
    climb_reserve: float = radians(2.0)
    entry_distance_m: float = 15.0
    entry_along_m: float = 5.0
    entry_course_error: float = radians(40)
    entry_altitude_error_m: float = 5.0
    track_distance_m: float = 22.0
    acquired_distance_m: float = 1.0
    acquired_course_error: float = radians(5)
    bank_command_rate: float = radians(35.0)
    climb_command_rate: float = radians(12.0)

    def __post_init__(self):
        if not all(isfinite(value) and value > 0 for value in vars(self).values()):
            raise ValueError("Guidance settings must be positive and finite.")
        if not (self.acquired_distance_m < self.entry_distance_m <= self.track_distance_m
                and self.acquired_course_error < self.entry_course_error < pi / 2):
            raise ValueError("Acquisition and tracking limits are inconsistent.")


@dataclass(frozen=True)
class GuidancePlan:
    """Preflight-checked path, profile and model inputs."""

    path: Path
    profile: ExecutionProfile
    aircraft: Config
    settings: GuidanceConfig
    wind: ConstantWind = CALM
    minimum_ground_speed_mps: float | None = None


@dataclass(frozen=True)
class Progress:
    """Explicit, replayable cursor and previous feedback sample."""

    section: int
    lap: int
    segment: int
    completed_laps: int
    committed_s: float
    projected_s: float
    time_s: float
    position: XYZ
    command: Command
    acquired: bool = False
    status: Status = "active"


@dataclass(frozen=True)
class Tracking:
    """Actual/model observation and its projected reference at this instant."""

    projection: Projection
    course_error: float
    altitude_error: float
    bank_feedforward: float
    snapshot: Snapshot
    command_limits: tuple[str, ...]
    wind_reference: dict | None = None


@dataclass(frozen=True)
class GuidanceUpdate:
    """One decision; a terminal result has no next aircraft command."""

    command: Command | None
    progress: Progress
    tracking: Tracking | None
    events: tuple[str, ...] = ()
    diagnostic: Diagnostic | None = None


def _error(code, path, message, item_id=None):
    raise GuidanceError(Diagnostic(code, path, message, item_id))


def _clip(value, limit):
    return max(-limit, min(limit, value))


def _angle(error):
    return (error + pi) % tau - pi


def _stall_bank(aircraft, speed):
    """Level-flight bank authority at the supplied true airspeed."""
    return min(aircraft.max_bank, acos(min(1.0, (aircraft.protected_speed / speed) ** 2)))


def _steady_bank(speed, curvature, gamma=0.0):
    return -atan(speed ** 2 * cos(gamma) * curvature / GRAVITY)


def wind_bank(curvature, triangle, *, flight_path=0.0):
    """Convert signed geographical curvature to FW-A1 bank at steady gamma."""
    normal = GRAVITY * cos(flight_path)
    return -atan(curvature * triangle.ground_speed_mps**2 / (normal * cos(triangle.crab_rad)))


def _wind_screen(segment, wind, speed, available_bank, reserve):
    geometry = segment.geometry
    east, north = geometry.evaluate(0).tangent
    head = atan2(north, east)
    headings = [head]
    if isinstance(geometry, Arc):
        sweep = geometry.sweep
        headings.append(head + sweep)
        direction = 1 if sweep > 0 else -1
        along_wind = atan2(wind.enu_mps[1], wind.enu_mps[0])
        for offset in (0, pi/2, pi, 3*pi/2):
            candidate = along_wind + offset
            if ((candidate - head) * direction) % tau <= abs(sweep) + 1e-12:
                headings.append(candidate)
    try:
        triangles = [wind_triangle(wind, speed, (cos(angle), sin(angle))) for angle in headings]
    except ValueError as error:
        code, explanation = str(error).split(": ", 1)
        _error(code, segment.source_path, explanation, segment.source_item_id)
    if wind.speed >= speed:
        _error("wind_outside_supported_envelope", segment.source_path,
               "FW-A3b requires wind magnitude below the requested airspeed.", segment.source_item_id)
    demand = max(abs(wind_bank(geometry.evaluate(0).curvature, value)) for value in triangles)
    if demand + reserve > available_bank:
        _error("wind_turn_infeasible", segment.source_path,
               f"Wind-aware bank {demand:.6f} rad plus reserve exceeds {available_bank:.6f} rad "
               "of bank/stall authority at the requested airspeed.", segment.source_item_id)
    return min(value.ground_speed_mps for value in triangles)


def prepare(
    mission: CompiledMission, profile: ExecutionProfile, aircraft: Config,
    settings: GuidanceConfig = GuidanceConfig(), *, wind: ConstantWind = CALM,
) -> GuidancePlan:
    """Check the supported subset and steady calm-air envelope before flight."""
    for field, value, expected in (
        ("platform", profile.platform, "fixed_wing"),
        ("guidance", profile.guidance, "continuous_fixed_wing"),
        ("speed.kind", profile.speed.kind, "air_total"),
        ("heading.type", profile.heading.type, "aircraft_managed"),
        ("entry", profile.entry, "first_tangent"),
        ("terminal", profile.terminal, "end_simulation"),
        ("cancel", profile.cancel, "end_simulation"),
        ("navigation_source", profile.navigation_source, "simulator"),
    ):
        if value != expected:
            _error("unsupported_profile", f"$.{field}", f"A3a requires {expected!r}.")
    for entry in mission.entries:
        if not isinstance(entry, Path):
            _error("unsupported_boundary", entry.source_path, f"A3a cannot execute {entry.kind!r}.",
                   entry.item_id)
        if entry.markers:
            boundary = entry.markers[0].boundary
            _error("unsupported_boundary", boundary.source_path, "Waypoint gate events are deferred.",
                   boundary.item_id)
    if len(mission.paths) != 1:
        _error("unsupported_path_count", "$.items", "A3a requires exactly one moving block.")

    speed, maximum = profile.speed.target_mps, profile.speed.max_mps
    if (not isfinite(speed) or not MIN_CRUISE <= speed <= MAX_CRUISE
            or maximum is not None and (not isfinite(maximum) or speed > maximum)):
        _error("invalid_airspeed", "$.speed.target_mps",
               f"Choose a target in {MIN_CRUISE:g}–{MAX_CRUISE:g} m/s within the profile maximum.")

    path = mission.paths[0]
    available_bank = _stall_bank(aircraft, speed)
    minimum_ground = None
    for segment in path.segments:
        ref = segment.geometry.evaluate(0.0)
        gamma = atan(ref.dz_ds)
        if abs(gamma) > aircraft.max_flight_path - settings.climb_reserve:
            _error("grade_infeasible", segment.source_path,
                   "Reference grade exceeds available climb/descent authority.", segment.source_item_id)
        if wind.speed:
            if ref.dz_ds != 0:
                _error("wind_requires_level_path", segment.source_path,
                       "Nonzero wind currently requires a level geographical path.", segment.source_item_id)
            segment_min = _wind_screen(segment, wind, speed, available_bank, settings.bank_reserve)
            minimum_ground = segment_min if minimum_ground is None else min(minimum_ground, segment_min)
        required = abs(_steady_bank(speed, ref.curvature, gamma))
        if not wind.speed and required + settings.bank_reserve > available_bank:
            _error("turn_infeasible", segment.source_path,
                   f"Steady bank {required:.6f} rad plus reserve exceeds {available_bank:.6f} rad "
                   "of bank/stall authority at the requested airspeed.", segment.source_item_id)
        if segment.length <= 2 * MAX_CRUISE * aircraft.step_s:
            _error("segment_too_short", segment.source_path,
                   "Segment is too short to resolve a directed crossing at the model tick.",
                   segment.source_item_id)
    return GuidancePlan(path, profile, aircraft, settings, wind, minimum_ground)


def _occurrence(path, progress):
    if any(type(index) is not int or index < 0
           for index in (progress.section, progress.lap, progress.segment)):
        raise ValueError("Progress indices must be nonnegative integers.")
    section = path.sections[progress.section]
    segment = section.segments[progress.segment]
    if progress.lap >= section.laps:
        raise ValueError("Lap is outside the active section.")
    lap_start = progress.lap * section.one_lap_length
    base = path.offsets[progress.section]
    start = base + (lap_start + section.offsets[progress.segment])
    end = base + (lap_start + section.offsets[progress.segment + 1])
    if progress.segment == len(section.segments) - 1 and progress.lap == section.laps - 1:
        end = path.offsets[progress.section + 1]
    return segment, start, end


def _plane(position, point, tangent):
    return sum((position[i] - point[i]) * tangent[i] for i in range(2))


def _project(path, position, segment, lo, hi):
    return path.project(position[:2], segment_ids=(segment.id,), bounds=(lo, hi))


def _advance_cursor(path, cursor, end):
    """Advance precisely one segment occurrence after a directed gate."""
    section = path.sections[cursor.section]
    cursor = replace(cursor, committed_s=end)
    if cursor.segment + 1 < len(section.segments):
        return replace(cursor, segment=cursor.segment + 1), ("segment_entered",)
    events = ()
    if section.closed:
        cursor = replace(cursor, completed_laps=cursor.completed_laps + 1)
        events = ("lap_completed",)
    if cursor.lap + 1 < section.laps:
        return replace(cursor, lap=cursor.lap + 1, segment=0), (*events, "segment_entered")
    if cursor.section + 1 < len(path.sections):
        return replace(cursor, section=cursor.section + 1, lap=0, segment=0), (*events, "segment_entered")
    return replace(cursor, status="complete"), (*events, "mission_completed")


def _decide(plan, snapshot, cursor, projection, events):
    settings, aircraft, path = plan.settings, plan.aircraft, plan.path
    state = snapshot.state
    sample = projection.sample
    course_error = _angle(atan2(sample.tangent[1], sample.tangent[0]) - snapshot.ground_course)
    altitude_error = sample.altitude - state.position[2]
    feedforward = _steady_bank(state.airspeed, sample.curvature, state.flight_path_angle)
    tracking = Tracking(projection, course_error, altitude_error, feedforward, snapshot, ())
    if cursor.status == "complete":
        return GuidanceUpdate(None, cursor, tracking, events)
    if (projection.distance > settings.track_distance_m or abs(course_error) >= pi / 2
            or abs(altitude_error) > settings.track_distance_m):
        return _failed(cursor, "tracking_lost", "Aircraft left the capture corridor.",
                       sample.source_item_id, tracking)

    if (not cursor.acquired and projection.distance <= settings.acquired_distance_m
            and abs(course_error) <= settings.acquired_course_error):
        cursor = replace(cursor, acquired=True)
        events = (*events, "path_acquired")

    horizontal_speed = hypot(*snapshot.ground_velocity[:2])
    preview = horizontal_speed * settings.lookahead_s
    target = path.lookahead(sample.s, preview, wrap=path.closed)
    # Extend only the feedback aim along the final tangent when the finite
    # endpoint clips the preview. Projection and completion stay on the path.
    missing = 0.0 if path.closed else max(0.0, sample.s + preview - path.length)
    east = target.position[0] + missing * target.tangent[0] - state.position[0]
    north = target.position[1] + missing * target.tangent[1] - state.position[1]
    eta = _angle(atan2(north, east) - snapshot.ground_course)
    pursuit = 2 * sin(_clip(eta, pi / 2)) / max(hypot(east, north), preview / 2)
    raw_bank = _steady_bank(state.airspeed, pursuit, state.flight_path_angle)
    if plan.wind.speed:
        projected_along = sum(v*t for v, t in zip(snapshot.ground_velocity, sample.tangent))
        if projected_along <= PROGRESS_FLOOR_MPS:
            return _failed(cursor, "wind_ground_progress", "Aircraft lost forward ground-track progress.",
                           sample.source_item_id, tracking)
        ground_course = snapshot.ground_course
        desired_course = atan2(north, east)
        horizontal_airspeed = state.airspeed * cos(state.flight_path_angle)
        try:
            actual, desired, nominal = (
                wind_triangle(plan.wind, horizontal_airspeed, tangent) for tangent in
                ((cos(ground_course), sin(ground_course)),
                 (cos(desired_course), sin(desired_course)), sample.tangent))
        except ValueError as error:
            code, explanation = str(error).split(": ", 1)
            return _failed(cursor, code, explanation, sample.source_item_id, tracking)
        # Pursuit already includes the path curvature at the lookahead aim.
        # Map it once using the local ground-to-air course Jacobian.
        raw_bank = wind_bank(pursuit, actual, flight_path=state.flight_path_angle)
        tracking = replace(tracking, bank_feedforward=wind_bank(
            sample.curvature, nominal, flight_path=state.flight_path_angle),
            wind_reference={"desired_ground_course_rad": desired_course,
                            "desired_air_course_rad": _angle(desired.air_course_rad),
                            "desired_crab_rad": desired.crab_rad,
                            "forward_ground_speed_mps": desired.ground_speed_mps,
                            "unclamped_bank_rad": raw_bank})
    bank = _clip(raw_bank, _stall_bank(aircraft, state.airspeed))
    preview_grade = (target.altitude - sample.altitude + missing * target.dz_ds) / preview
    raw_climb = atan(preview_grade + altitude_error / (horizontal_speed * settings.altitude_response_s))
    climb = _clip(raw_climb, aircraft.max_flight_path)

    dt = aircraft.step_s
    prior = cursor.command
    next_bank = prior.bank + _clip(bank - prior.bank, min(aircraft.max_bank_rate, settings.bank_command_rate) * dt)
    next_climb = prior.flight_path_angle + _clip(
        climb - prior.flight_path_angle, min(aircraft.max_flight_path_rate, settings.climb_command_rate) * dt,
    )
    limits = tuple(name for active, name in (
        (raw_bank != bank, "guidance_bank_envelope"),
        (raw_climb != climb, "guidance_climb_envelope"),
        (abs(next_bank - bank) > 1e-12, "guidance_bank_slew"),
        (abs(next_climb - climb) > 1e-12, "guidance_climb_slew"),
    ) if active)
    command = Command(plan.profile.speed.target_mps, next_bank, next_climb)
    return GuidanceUpdate(command, replace(cursor, command=command),
                          replace(tracking, command_limits=limits), events)


def _failed(cursor, code, message, item_id=None, tracking=None):
    return GuidanceUpdate(None, replace(cursor, status="failed"), tracking, ("mission_failed",),
                          Diagnostic(code, "$.progress", message, item_id))


def initialize(plan: GuidancePlan, initial: State, *, snapshot: Snapshot | None = None) -> GuidanceUpdate:
    """Validate an airborne entry and produce the first command without moving it."""
    path, limits = plan.path, plan.settings
    entry = path.evaluate(0.0)
    try:
        command = Command(initial.airspeed, initial.bank, initial.flight_path_angle)
        if snapshot is None:
            snapshot = observe(plan.aircraft, initial, command, wind=plan.wind)
    except ValueError as error:
        _error("invalid_initial_state", "$.initial", str(error), entry.source_item_id)
    maximum = plan.profile.speed.max_mps
    if maximum is not None and initial.airspeed > maximum:
        _error("initial_speed_exceeds_maximum", "$.initial.airspeed",
               "Initial airspeed exceeds the profile maximum.", entry.source_item_id)
    if (dist(initial.position[:2], entry.position[:2]) > limits.entry_distance_m
            or abs(_plane(initial.position, entry.position, entry.tangent)) > limits.entry_along_m
            or abs(initial.position[2] - entry.altitude) > limits.entry_altitude_error_m
            or abs(_angle(atan2(entry.tangent[1], entry.tangent[0]) - snapshot.ground_course))
            > limits.entry_course_error):
        _error("entry_outside_capture", "$.initial", "Initial state is outside the first tangent gate.",
               entry.source_item_id)
    segment = path.sections[0].segments[0]
    projection = _project(path, initial.position, segment, 0.0,
                          min(limits.entry_along_m, segment.length / 2))
    s = projection.sample.s
    cursor = Progress(0, 0, 0, 0, s, s, initial.time_s, initial.position, command)
    return _decide(plan, snapshot, cursor, projection, ("mission_started",))


def update(plan: GuidancePlan, snapshot: Snapshot, previous: Progress) -> GuidanceUpdate:
    """Advance guidance from one new FW-A1 snapshot, without stepping the model."""
    if previous.status in ("complete", "failed"):
        return GuidanceUpdate(None, previous, None)
    path, aircraft = plan.path, plan.aircraft
    state = snapshot.state
    dt = state.time_s - previous.time_s
    position = state.position
    if previous.status != "active" or len(position) != 3 or len(previous.position) != 3:
        return _failed(previous, "invalid_progress_input", "Invalid progress status or ENU position.")
    numeric = (*position, *previous.position, *snapshot.ground_velocity, snapshot.ground_course,
               snapshot.body_heading, state.airspeed, state.bank, state.flight_path_angle,
               snapshot.stall_ratio, snapshot.effective_load, snapshot.body_pitch_rate,
               previous.projected_s, previous.committed_s, dt)
    if (not all(isfinite(value) for value in numeric)
            or not isclose(dt, aircraft.step_s, rel_tol=0.0, abs_tol=1e-9)
            or dist(position, previous.position) > (MAX_CRUISE + plan.wind.speed) * aircraft.step_s + 1e-7
            or not MIN_CRUISE - 1e-9 <= state.airspeed <= MAX_CRUISE + 1e-9
            or len(snapshot.ground_velocity) != 3
            or hypot(*snapshot.ground_velocity[:2]) <= 0.0):
        return _failed(previous, "invalid_progress_input", "Expected one finite, reachable aircraft tick.")
    maximum = plan.profile.speed.max_mps
    if not snapshot.stall_margin_ok or maximum is not None and state.airspeed > maximum + 1e-9:
        return _failed(previous, "aircraft_envelope", "Measured stall margin or profile speed limit failed.")
    try:
        segment, start, end = _occurrence(path, previous)
        laps = sum(section.laps for section in path.sections[:previous.section] if section.closed)
        if previous.completed_laps != laps + previous.lap:
            raise ValueError("Completed laps disagree with the active occurrence.")
        if not start <= previous.committed_s <= end or not start <= previous.projected_s <= previous.committed_s:
            raise ValueError("Progress is outside the active segment occurrence.")
        reach_speed = hypot(*snapshot.ground_velocity[:2]) if plan.wind.speed else state.airspeed
        reach = 2.0 * reach_speed * dt
        lo = max(start, previous.committed_s - 2.0)
        hi = min(end, previous.committed_s + reach)
        projection = _project(path, position, segment, lo, hi)
    except (IndexError, ValueError) as error:
        return _failed(previous, "invalid_progress", str(error))

    s = projection.sample.s
    cursor = replace(previous, projected_s=s, committed_s=max(s, previous.committed_s),
                     time_s=state.time_s, position=position)
    endpoint = segment.geometry.evaluate(segment.length)
    old_plane = _plane(previous.position, endpoint.position, endpoint.tangent)
    new_plane = _plane(position, endpoint.position, endpoint.tangent)
    events = ()
    if (old_plane < 0 <= new_plane
            and end - s <= max(1.5, 3 * reach)
            and dist(position[:2], endpoint.position[:2]) <= plan.settings.track_distance_m
            and abs(position[2] - endpoint.altitude) <= plan.settings.track_distance_m
            and sum(v * t for v, t in zip(snapshot.ground_velocity, endpoint.tangent)) > 0):
        cursor, events = _advance_cursor(path, cursor, end)
        if cursor.status != "complete":
            new_segment, new_start, new_end = _occurrence(path, cursor)
            projection = _project(path, position, new_segment, new_start, min(new_end, new_start + reach))
            s = projection.sample.s
            cursor = replace(cursor, projected_s=s, committed_s=s)
    if cursor.status == "active" and not events and new_plane > plan.settings.track_distance_m and end - s < 1.5:
        return _failed(cursor, "missed_directed_gate", "Aircraft passed the endpoint without a valid crossing.",
                       segment.source_item_id)
    return _decide(plan, snapshot, cursor, projection, events)
