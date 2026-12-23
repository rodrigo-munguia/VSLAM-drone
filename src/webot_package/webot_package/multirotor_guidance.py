"""Simulation-tick holonomic guidance for the existing Mavic velocity branch."""

from dataclasses import dataclass, replace
from math import atan, atan2, ceil, cos, degrees, hypot, isfinite, radians, sin, tan

from .mission_contract import Capabilities, ContractError, validate_semantics
from .mission_geometry import compile_mission
from .multirotor_site import EARTH_SITE

CAPABILITIES = Capabilities(
    platform="multirotor", guidance={"continuous_holonomic"},
    items={"line", "arc", "orbit", "circuit", "rounded_waypoints"},
    heading={"fixed"}, speed={"ground_horizontal"}, navigation_source={"simulator"},
    entry={"first_tangent"}, terminal={"end_simulation"}, cancel={"brake_to_hold"},
)


def clamp(value, limit):
    return max(-limit, min(value, limit))


def wrap(angle):
    return atan2(sin(angle), cos(angle))


YAW_GAIN = 1.2
YAW_RATE_LIMIT = 0.6


def heading_command(reference, actual, feedforward=0.0):
    error = wrap(reference - actual)
    feedback = YAW_GAIN * error
    raw = feedback + feedforward
    return error, feedback, raw, clamp(raw, YAW_RATE_LIMIT)


def limit_vector(vector, limit):
    length = hypot(*vector)
    return tuple(value * min(1.0, limit / length) for value in vector) if length else vector


def prepare(mission, profile, *, accel_limit, tilt_limit, gravity, experimental_speed=False,
            experimental_headroom=False, tangent_heading=False, mixed_actions=False, site=EARTH_SITE):
    """Check the registered site and reserve velocity-loop acceleration authority."""
    capabilities = (replace(CAPABILITIES, heading={"fixed", "path_tangent"})
                    if tangent_heading else CAPABILITIES)
    if mixed_actions:
        capabilities = replace(capabilities, items=capabilities.items | {"waypoint.stop", "hover", "vertical_takeoff", "vertical_land"})
    errors = validate_semantics(mission, profile, capabilities)
    if errors:
        raise ContractError(errors[0])
    compiled = compile_mission(mission)
    if compiled.frame.registration != site.registration or compiled.frame.altitude != site.altitude:
        raise ValueError(f"requires the audited {site.registration} {site.altitude} registration")
    mixed = len(compiled.entries) != 1 or len(compiled.paths) != 1
    if not compiled.paths or any(path.markers for path in compiled.paths) or mixed and not mixed_actions:
        raise ValueError("requires a supported moving path; stationary actions require native velocity")
    path = compiled.paths[0]
    speed = profile.speed.target_mps
    cruise_limit, reference_limit = (5, 5.5) if experimental_speed else (4, 4.5)
    if experimental_headroom:
        if not experimental_speed:
            raise ValueError("experimental reference headroom requires experimental speed")
        reference_limit = 7.0
    if not 1 <= speed <= cruise_limit or profile.speed.max_mps > reference_limit:
        raise ValueError(f"cruise range is 1–{cruise_limit:g} m/s with a maximum reference "
                         f"of {reference_limit:g} m/s")
    authority = 0.65 * min(accel_limit, gravity * tan(tilt_limit))
    altitude = path.evaluate(0).position[2]
    minimum_z, maximum_z = site.cruise_z_m
    if not minimum_z <= altitude <= maximum_z:
        raise ValueError(f"audited world-up reference altitude range is {minimum_z:g}–{maximum_z:g} m")
    for segment in (segment for block in compiled.paths for segment in block.segments):
        if segment.length > 2000:
            raise ValueError("segment exceeds audited footprint")
        count = ceil(segment.length)
        for index in range(count + 1):
            ref = segment.geometry.evaluate(index * segment.length / count)
            if abs(ref.position[2] - altitude) > 1e-8:
                raise ValueError("requires constant altitude")
            if not site.contains(ref.position[:2]):
                raise ValueError(f"path lacks {site.margin_m:g} m tracking and braking allowance")
            lateral = speed ** 2 * abs(ref.curvature)
            if lateral > authority:
                raise ValueError(f"turn requires {lateral:.2f} m/s² and "
                                 f"{degrees(atan(lateral / gravity)):.1f} deg tilt")
    if mixed:
        from .multirotor_mixed import MixedPlan
        return MixedPlan.from_compiled(compiled, altitude, site)
    return path


@dataclass(frozen=True)
class Observation:
    time: float
    position: tuple
    velocity: tuple
    attitude: tuple
    yaw_rate: float
    ground_contact: bool = False


ALTITUDE_GAIN = 0.8
CLIMB_LIMIT = 1.6

OVERSPEED_DURATION_S = 0.24
DEFAULT_REFERENCE_SLEW = 0.85


def validate_reference_slew(limit):
    if not isfinite(limit) or not 0 < limit <= 2.0:
        raise ValueError("--max-reference-slew-mps2 must be greater than 0 and at most 2.0")
    return limit


def overspeed_limit(target):
    return min(5.70, target + 0.70)


class Guidance:
    """Own acquisition, directed path traversal, and velocity braking for one run."""

    def __init__(self, path, profile, dt, *, experimental_headroom=False, reference_slew=None,
                 tangent_yaw_feedforward=False):
        self.path = path
        self.profile = profile
        self.dt = dt
        self.reference_slew = (DEFAULT_REFERENCE_SLEW if reference_slew is None
                               else validate_reference_slew(reference_slew))
        self.record_reference = experimental_headroom or reference_slew is not None
        self.entry = path.evaluate(0)
        self.altitude = self.entry.position[2]
        self.tangent_heading = profile.heading.type == "path_tangent"
        self.heading = (atan2(self.entry.tangent[1], self.entry.tangent[0])
                        if self.tangent_heading else radians(profile.heading.heading_deg))
        self.tangent_yaw_feedforward = tangent_yaw_feedforward
        self.heading_sample = self.entry
        self.heading_diagnostics = {}
        self.speed = profile.speed.target_mps
        self.progress = 0.0
        self.phase = "takeoff"
        self.status = None
        self.cause = None
        self.previous_time = None
        self.command = (0.0, 0.0)
        self.settled_since = None
        self.ramp_start = None
        self.speed_trim = 0.0
        self.overspeed_since = None
        self.speed_guard = overspeed_limit(self.speed) if experimental_headroom else None
        self.reference_diagnostics = {}
        self.events = []
        self.segment = self.entry.segment_id
        self.laps = 0
        self.lap_gates = (
            path.offsets[index] + lap * section.one_lap_length
            for index, section in enumerate(path.sections) if section.closed
            for lap in range(1, section.laps + 1)
        )
        self.next_lap = next(self.lap_gates, None)

    def motion_target(self):
        """Cruise target and trim permission used by the ordinary follower."""
        return self.speed, True

    def acquire_complete(self, timestamp):
        self.phase = "accelerate"
        self.ramp_start = timestamp
        self.events.append("entry_acquired")

    def reached_endpoint(self):
        self.brake("complete", "directed final gate")
        return True

    def moving_finished(self, obs):
        pass

    def stationary_target(self, obs):
        return (0.0, 0.0)

    def deadline(self):
        return 160 + 2 * self.path.length / self.speed

    def brake(self, status, cause):
        if self.status is None:
            self.status, self.cause = status, cause
            self.speed_trim = 0.0
            self.phase = "braking"
            self.settled_since = None
            self.events.append(status if status != "complete" else "mission_completed")

    def settled(self, time, condition, duration):
        if not condition:
            self.settled_since = None
            return False
        if self.settled_since is None:
            self.settled_since = time
        return time - self.settled_since >= duration

    def observe(self, obs):
        timestamp = obs.time
        if (not all(map(isfinite, (timestamp, *obs.position, *obs.velocity, *obs.attitude, obs.yaw_rate)))
                or self.previous_time is not None
                and abs(timestamp - self.previous_time - self.dt) > 1e-7):
            raise ValueError("missing, repeated or invalid sensor boundary")
        self.previous_time = timestamp

    def tick(self, obs, cancel=False):
        self.events = []
        self.observe(obs)
        timestamp = obs.time
        p, v, yaw = obs.position, obs.velocity, obs.attitude[2]
        altitude_error = self.altitude - p[2]
        heading_error, _, _, yaw_rate = heading_command(self.heading, yaw)
        heading_feedforward = 0.0
        climb = clamp(ALTITUDE_GAIN * altitude_error, CLIMB_LIMIT)
        if cancel:
            self.brake("cancelled", "operator request")
        if self.status is None and timestamp > self.deadline():
            self.brake("failed", "lifecycle timeout")

        desired = (0.0, 0.0)
        projection = None
        ref = self.entry
        ground_speed = hypot(*v[:2])
        if self.speed_guard is not None:
            if self.phase in ("accelerate", "tracking", "approach") and ground_speed > self.speed_guard:
                if self.overspeed_since is None:
                    self.overspeed_since = timestamp
                if timestamp - self.overspeed_since >= OVERSPEED_DURATION_S - 1e-9:
                    self.brake("failed", "experimental ground-speed guard")
                    self.events.append("overspeed_guard")
            else:
                self.overspeed_since = None
        correction = tangent_speed = 0.0
        trim_bounded = False
        if self.phase == "takeoff":
            if self.settled(timestamp, abs(altitude_error) < 0.75 and abs(v[2]) < 0.4
                            and abs(heading_error) < radians(3), 1):
                self.phase = "acquire"
                self.events.append("altitude_acquired")
                self.settled_since = None
        elif self.phase == "acquire":
            entry_error = tuple(target - current for target, current in zip(self.entry.position[:2], p))
            desired = limit_vector(tuple(0.6 * error for error in entry_error), 3.0)
            if self.settled(timestamp, hypot(*entry_error) < 0.45 and ground_speed < 0.5, 0.5):
                self.acquire_complete(timestamp)
        if self.phase in ("accelerate", "tracking", "approach"):
            lo = max(0.0, self.progress - 0.4)
            hi = min(self.path.length, self.progress + max(0.06, 2 * ground_speed * self.dt))
            projection = self.path.project(p[:2], bounds=(lo, hi))
            projected = projection.sample
            gate = sum((a - b) * t for a, b, t in zip(p, projected.position, projected.tangent))
            forward = sum(speed * tangent for speed, tangent in zip(v, projected.tangent))
            if forward > 0 and (gate >= -1e-6 or projected.s < hi):
                self.progress = max(self.progress, projected.s)
            ref = self.path.lookahead(self.progress, 0.45 * self.speed)
            tangent = projected.tangent
            left = (-tangent[1], tangent[0])
            correction = clamp(-0.8 * projection.cross_track, 1.2)
            # Preserve the baseline tracking and speed-trim entry time during slew experiments.
            if self.phase == "accelerate" and timestamp - self.ramp_start >= self.speed / DEFAULT_REFERENCE_SLEW + 0.5:
                self.phase = "tracking"
                self.events.append("tracking_started")
            tangent_speed, trim_enabled = self.motion_target()
            if self.phase == "tracking" and trim_enabled:
                proposed_trim = self.speed_trim + 0.6 * (self.speed - ground_speed) * self.dt
                self.speed_trim = max(0.0, min(self.profile.speed.max_mps - self.speed, proposed_trim))
                trim_bounded = self.speed_trim != proposed_trim
            desired = tuple((tangent_speed + self.speed_trim) * t + correction * n
                            for t, n in zip(ref.tangent, left))
            active = self.path.evaluate(self.progress)
            if self.tangent_heading:
                heading = atan2(active.tangent[1], active.tangent[0])
                if self.tangent_yaw_feedforward:
                    heading_feedforward = wrap(heading - self.heading) / self.dt
                self.heading = heading
                self.heading_sample = active
            if active.segment_id != self.segment:
                self.segment = active.segment_id
                self.events.append("segment_entered")
            while self.next_lap is not None and self.progress >= self.next_lap:
                self.laps += 1
                self.next_lap = next(self.lap_gates, None)
                self.events.append("lap_completed")
            if self.progress >= self.path.length and self.reached_endpoint():
                desired = (0.0, 0.0)
            elif projection.distance > 12:
                self.brake("failed", "tracking corridor exceeded")
                desired = (0.0, 0.0)
            self.moving_finished(obs)
        if self.phase in ("settling", "hover", "heading_prepare"):
            desired = self.stationary_target(obs)
        if self.phase == "braking":
            if self.settled(timestamp, ground_speed < 0.3 and abs(v[2]) < 0.4
                            and abs(altitude_error) < 1.0, 2):
                self.phase = "hold"
                self.events.append("hold_established")

        unlimited = desired
        desired = limit_vector(desired, self.profile.speed.max_mps)
        if self.record_reference:
            moving = self.phase in ("accelerate", "tracking", "approach")
            self.reference_diagnostics = {
                "tangential_target": tangent_speed if moving else 0.0,
                "trim": self.speed_trim,
                "cross_track_correction": correction if moving else 0.0,
                "pre_limit_enu": unlimited,
                "limited_enu": desired,
                "trim_clamped": trim_bounded if moving else False,
                "vector_clipped": hypot(*unlimited) > self.profile.speed.max_mps,
                "overspeed_since": self.overspeed_since,
            }
        change = limit_vector(tuple(target - previous for target, previous in zip(desired, self.command)),
                              self.reference_slew * self.dt)
        self.command = tuple(previous + delta for previous, delta in zip(self.command, change))
        if self.tangent_heading:
            if self.phase not in ("accelerate", "tracking", "approach"):
                heading_feedforward = 0.0
            error, feedback, raw, yaw_rate = heading_command(self.heading, yaw, heading_feedforward)
            self.heading_diagnostics = {
                "policy": "path_tangent", "tangent": self.heading_sample.tangent,
                "curvature": self.heading_sample.curvature, "progress": self.heading_sample.s,
                "error": error, "feedback": feedback, "feedforward": heading_feedforward,
                "unlimited_rate": raw, "rate_limit": YAW_RATE_LIMIT,
            }
        return self.command, climb, yaw_rate, ref, projection
