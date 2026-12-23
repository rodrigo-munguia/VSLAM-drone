"""Stop and hover lifecycle for the native multirotor velocity follower."""

from dataclasses import dataclass
from math import atan2, dist, hypot, radians, sqrt

from .mission_geometry import Boundary, Path, VerticalAction
from .multirotor_site import EARTH_SITE, Site
from .multirotor_guidance import ALTITUDE_GAIN, CLIMB_LIMIT, Guidance, clamp, heading_command, limit_vector, wrap

SETTLE_SECONDS = 1.0
ACTION_TIMEOUT = 25.0
STOP_ACCEL = 0.55
CAPTURE_DISTANCE = 1.0
CONTACT_HEIGHT_TOLERANCE = 0.07
PAD_RADIUS_M = 0.6
VERTICAL_TIMEOUT_S = 100.0


@dataclass(frozen=True)
class MixedPlan:
    """Ordered, preflight-validated moving blocks and stationary boundaries."""

    entries: tuple
    takeoff: VerticalAction | None = None
    landing: VerticalAction | None = None
    site: Site = EARTH_SITE

    @classmethod
    def from_compiled(cls, compiled, altitude, site=EARTH_SITE):
        entries = compiled.entries
        takeoff = landing = None
        if isinstance(entries[0], VerticalAction):
            takeoff, landing = entries[0], entries[-1]
            for action, point in ((takeoff, takeoff.start), (landing, landing.end)):
                if point[:2] != site.pad_xy_m or abs(point[2] - site.touchdown_z_m) > 0.01:
                    pad = (*site.pad_xy_m, site.touchdown_z_m)
                    raise ValueError(f"{action.item_id}: use the audited {site.registration} pad {pad}")
            if takeoff.end[2] != altitude or landing.start[2] != altitude:
                raise ValueError("vertical phases must meet the airborne cruise altitude")
            entries = entries[1:-1]
            if isinstance(entries[-1], Path):
                entries += (Boundary(landing.item_id, landing.source_path, "stop", landing.start),)
        for entry in entries:
            if isinstance(entry, Boundary):
                if entry.kind not in ("stop", "hover"):
                    raise ValueError(f"{entry.item_id}: unsupported stationary boundary")
                if abs(entry.position[2] - altitude) > 1e-8:
                    raise ValueError(f"{entry.item_id}: stationary altitude must match the moving blocks")
                if not site.contains(entry.position[:2]):
                    raise ValueError(f"{entry.item_id}: stationary position outside audited footprint")
            elif entry.length < 3:
                raise ValueError("mixed moving blocks shorter than 3 m are unsupported")
        if any(abs(path.evaluate(0).position[2] - altitude) > 1e-8 for path in compiled.paths):
            raise ValueError("mixed blocks require one constant world-up altitude")
        return cls(entries, takeoff, landing, site)

    @property
    def paths(self):
        return tuple(entry for entry in self.entries if isinstance(entry, Path))

    @property
    def sections(self):
        return tuple(section for path in self.paths for section in path.sections)

    @property
    def segments(self):
        return tuple(segment for path in self.paths for segment in path.segments)

    @property
    def length(self):
        return sum(path.length for path in self.paths)

    def metadata(self):
        actions = []
        for entry in self.entries:
            if isinstance(entry, Boundary):
                actions.append({"kind": entry.kind, "item_id": entry.item_id,
                                "position": entry.position, "seconds": entry.seconds})
            else:
                actions.append({"kind": "move", "items": list(dict.fromkeys(
                    segment.source_item_id for segment in entry.segments)), "distance_m": entry.length})
        if self.takeoff:
            actions.insert(0, {"kind": self.takeoff.kind, "item_id": self.takeoff.item_id,
                               "from": self.takeoff.start, "to": self.takeoff.end})
            actions.append({"kind": self.landing.kind, "item_id": self.landing.item_id,
                            "from": self.landing.start, "to": self.landing.end})
        return {"moving_blocks": len(self.paths), "stationary_actions": len(self.entries) - len(self.paths),
                "actions": actions}


class MixedGuidance(Guidance):
    """Reuse the follower and command slew, advancing authored actions at physics ticks."""

    def __init__(self, plan, profile, dt, **options):
        super().__init__(plan.paths[0], profile, dt, **options)
        self.plan, self.options = plan, options
        self.index = 0
        self.block = 0
        self.stationary_index = 0
        self.distance_done = 0.0
        self.action_since = None
        self.hover_since = None
        self.arrival_heading = None
        self.next_heading = None
        self.mixed_events = []
        self.boundary = None
        self.gate_valid = False
        self.pending_endpoint = False
        self.capture_pending = False
        self.stop_speed = self.speed
        self.mixed_diagnostics = {}
        self.motors_armed = self.plan.takeoff is None
        self.landing_started = False
        self.terminal_context = None
        if self.plan.takeoff:
            self.phase = "grounded_preparation"

    def deadline(self):
        return 160 + 3 * self.plan.length / self.speed + len(self.plan.entries)*ACTION_TIMEOUT + sum(
            entry.seconds or 0 for entry in self.plan.entries if isinstance(entry, Boundary))

    def record(self, event, **fields):
        self.mixed_events.append({"event": event, **fields})

    def begin_stationary(self, timestamp):
        self.boundary = self.plan.entries[self.index]
        self.phase = "settling"
        self.gate_valid = False
        self.action_since = timestamp
        self.settled_since = self.hover_since = None
        self.speed_trim = 0.0
        self.arrival_heading = self.heading
        self.record("action_started", item=self.boundary.item_id, kind=self.boundary.kind)

    def acquire_complete(self, timestamp):
        if isinstance(self.plan.entries[0], Boundary):
            self.begin_stationary(timestamp)
        else:
            super().acquire_complete(timestamp)
            self.record("block_started", block=self.block)

    def stop_ahead(self):
        return self.index + 1 < len(self.plan.entries) and isinstance(self.plan.entries[self.index+1], Boundary)

    def approach_speed(self, remaining):
        return min(self.speed, sqrt(2 * STOP_ACCEL * remaining))

    def motion_target(self):
        self.stop_speed = self.speed
        if self.stop_ahead():
            remaining = max(0.0, self.path.length - self.progress)
            self.stop_speed = self.approach_speed(remaining)
            if self.stop_speed < self.speed and self.phase != "approach":
                self.phase = "approach"
                self.speed_trim = 0
                self.record("approach_started", block=self.block, remaining_m=remaining)
            if remaining <= CAPTURE_DISTANCE:
                self.pending_endpoint = True
            return self.stop_speed, self.phase != "approach"
        return self.speed, True

    def reached_endpoint(self):
        if self.stop_ahead():
            self.pending_endpoint = True
            return True
        self.record("block_completed", block=self.block)
        return super().reached_endpoint()

    def prepare_heading(self, now):
        self.phase = "heading_prepare"
        self.action_since = now
        self.settled_since = None
        entry = self.plan.entries[self.index]
        tangent = entry.evaluate(0).tangent
        self.next_heading = atan2(tangent[1], tangent[0]) if self.tangent_heading else self.heading
        self.heading = self.next_heading
        self.heading_sample = entry.evaluate(0)
        self.record("heading_prepare_started", heading_rad=self.heading)

    def next_entry(self, now):
        self.index += 1
        if self.index == len(self.plan.entries):
            if self.plan.landing:
                self.phase = "vertical_land"
                self.landing_started = True
                self.action_since = now
                self.settled_since = None
                self.record("landing_started", item=self.plan.landing.item_id)
                return
            self.brake("complete", "final stationary action completed")
            # Stationary action already passed the stricter position/speed dwell.
            self.phase = "hold"
            return
        entry = self.plan.entries[self.index]
        if isinstance(entry, Boundary):
            self.begin_stationary(now)
            return
        self.prepare_heading(now)

    def resume(self, time):
        prior_command = self.command
        prior_events = self.events
        path = self.plan.entries[self.index]
        Guidance.__init__(self, path, self.profile, self.dt, **self.options)
        self.command = prior_command
        self.events = prior_events
        self.previous_time = self.ramp_start = time
        self.phase = "accelerate"
        self.boundary = None
        self.block = sum(isinstance(entry, Path) for entry in self.plan.entries[:self.index])
        self.distance_done = sum(path.length for path in self.plan.paths[:self.block])
        self.gate_valid = False
        self.stop_speed = self.approach_speed(path.length) if self.stop_ahead() else self.speed
        self.events.append("entry_acquired")
        self.record("block_started", block=self.block)

    def stationary_target(self, obs):
        target = self.boundary.position
        error = tuple(a-b for a, b in zip(target, obs.position))
        self.gate_valid = (hypot(*error[:2]) <= 0.5 and hypot(*obs.velocity[:2]) <= 0.15
                           and abs(error[2]) <= 0.5 and abs(obs.velocity[2]) <= 0.15
                           and abs(wrap(self.heading-obs.attitude[2])) <= radians(3))
        time = obs.time
        limit = ACTION_TIMEOUT
        if self.phase == "hover":
            limit += self.boundary.seconds
        if time - self.action_since > limit:
            self.brake("failed", f"{self.boundary.item_id}: stationary {self.phase} timeout")
            return (0.0, 0.0)
        if self.phase == "heading_prepare":
            if self.settled(time, self.gate_valid, SETTLE_SECONDS):
                self.record("heading_prepared", residual_rad=wrap(self.heading-obs.attitude[2]))
                self.resume(time)
                return (0.0, 0.0)
        elif self.phase == "settling":
            if self.settled(time, self.gate_valid, SETTLE_SECONDS):
                self.commit_captured_block()
                if self.boundary.kind == "hover":
                    self.phase = "hover"
                    self.hover_since = time
                    self.action_since = time
                    self.record("hover_started", item=self.boundary.item_id)
                else:
                    self.complete_action(time)
        else:
            if not self.gate_valid:
                if self.hover_since is not None:
                    self.record("hover_interrupted", item=self.boundary.item_id)
                self.hover_since = None
                self.settled_since = None
            elif self.hover_since is None:
                if self.settled(time, True, SETTLE_SECONDS):
                    self.hover_since = time
                    self.record("hover_started", item=self.boundary.item_id)
            elif time - self.hover_since + 1e-9 >= self.boundary.seconds:
                self.complete_action(time, valid_seconds=time - self.hover_since)
        if self.phase == "hold":
            return (0.0, 0.0)
        return limit_vector(tuple(0.6 * axis for axis in error[:2]), 1.2)

    def complete_action(self, time, **fields):
        self.record("action_completed", item=self.boundary.item_id, kind=self.boundary.kind, **fields)
        self.stationary_index += 1
        self.hover_since = None
        self.next_entry(time)

    def moving_finished(self, obs):
        if self.pending_endpoint:
            self.pending_endpoint = False
            if self.status is None:
                self.record("endpoint_capture_started", block=self.block, progress_m=self.progress)
                self.index += 1
                self.capture_pending = True
                if self.tangent_heading:
                    self.heading_sample = self.path.evaluate(self.path.length)
                    tangent = self.heading_sample.tangent
                    self.heading = atan2(tangent[1], tangent[0])
                self.begin_stationary(obs.time)

    def vertical_tick(self, obs, cancel):
        time = obs.time
        self.events = []
        if self.action_since is None:
            self.action_since = time
        landing = self.landing_started
        action = self.plan.landing if landing else self.plan.takeoff
        target = action.end
        grounded = (obs.ground_contact and dist(obs.position[:2], self.plan.site.pad_xy_m) <= PAD_RADIUS_M
                    and abs(obs.position[2] - self.plan.site.touchdown_z_m) <= CONTACT_HEIGHT_TOLERANCE
                    and hypot(*obs.velocity) <= 0.12)
        if cancel and self.status is None:
            self.terminal_context = self.phase
            if self.phase == "vertical_takeoff":
                self.altitude = obs.position[2]
                return super().tick(obs, cancel=True)
            self.status, self.cause = "cancelled", "operator request"
            self.events.append("cancelled")
            if not landing:
                self.phase = "hold"
        self.observe(obs)
        climb = 0.0
        desired = (0.0, 0.0)
        heading_error, _, _, yaw_rate = heading_command(self.heading, obs.attitude[2])
        if self.phase != "hold" and time - self.action_since > VERTICAL_TIMEOUT_S:
            self.terminal_context = self.phase
            if self.status is None:
                self.status, self.cause = "failed", f"{action.item_id}: {self.phase} timeout"
                self.events.append("failed")
            else:
                self.cause += "; grounded confirmation timed out"
            self.phase = "hold"
        elif self.phase == "grounded_preparation" and self.settled(time, grounded, SETTLE_SECONDS):
            self.record("grounded_ready", item=action.item_id)
            self.motors_armed = True
            self.phase = "vertical_takeoff"
            self.action_since = time
            self.settled_since = None
            self.record("takeoff_started", item=action.item_id)
        elif self.phase == "vertical_takeoff":
            error_z = target[2] - obs.position[2]
            climb = clamp(ALTITUDE_GAIN * error_z, CLIMB_LIMIT)
            desired = limit_vector(tuple(0.6 * (p - q) for p, q in zip(target[:2], obs.position[:2])), 1.2)
            settled = (abs(error_z) < .75 and abs(obs.velocity[2]) < .4
                       and abs(heading_error) < radians(3) and dist(target[:2], obs.position[:2]) < .45
                       and hypot(*obs.velocity[:2]) < .5)
            if self.settled(time, settled, SETTLE_SECONDS):
                self.record("takeoff_completed", item=action.item_id)
                self.events.append("altitude_acquired")
                if isinstance(self.plan.entries[0], Boundary):
                    self.begin_stationary(time)
                else:
                    self.prepare_heading(time)
                    self.boundary = Boundary(action.item_id, action.source_path, "stop", target)
        elif self.phase == "vertical_land":
            if obs.position[2] <= self.plan.site.touchdown_z_m + .2:
                self.motors_armed = False
                self.phase = "touchdown_settling"
                self.settled_since = None
                self.record("landing_motor_cutoff", item=action.item_id)
            else:
                climb = -1.0
                desired = limit_vector(tuple(0.6 * (p - q) for p, q in zip(target[:2], obs.position[:2])), 1.2)
        elif self.phase == "touchdown_settling" and self.settled(time, grounded, SETTLE_SECONDS):
            self.record("grounded_confirmed", item=action.item_id)
            self.record("landing_completed", item=action.item_id)
            self.terminal_context = self.terminal_context or "landed"
            if self.status is None:
                self.status, self.cause = "complete", "verified grounded landing"
                self.events.append("mission_completed")
            self.phase = "landed"
        change = limit_vector(tuple(a - b for a, b in zip(desired, self.command)),
                              self.reference_slew * self.dt)
        self.command = tuple(a + b for a, b in zip(self.command, change))
        return self.command, climb, yaw_rate, self.entry, None

    def tick(self, obs, cancel=False):
        self.mixed_events = []
        vertical = self.phase in ("grounded_preparation", "vertical_takeoff", "vertical_land", "touchdown_settling")
        if cancel and self.plan.takeoff and self.terminal_context is None:
            self.terminal_context = self.phase
        result = self.vertical_tick(obs, cancel) if vertical else super().tick(obs, cancel)
        if vertical:
            self.mixed_diagnostics = {
                "block": self.block, "item_id": (self.plan.landing if self.landing_started else self.plan.takeoff).item_id,
                "cumulative_progress_m": self.distance_done + self.progress,
                "events": self.mixed_events, "ground_contact": obs.ground_contact,
                "motors_armed": self.motors_armed,
            }
            return result
        target = self.boundary.position if self.boundary else None
        self.mixed_diagnostics = {
            "block": self.block, "action_index": self.stationary_index,
            "item_id": self.boundary.item_id if self.boundary else result[3].source_item_id,
            "local_progress_m": self.progress, "cumulative_progress_m": self.distance_done + self.progress,
            "remaining_m": self.path.length - self.progress, "cruise_target_mps": self.speed,
            "active_target_mps": self.stop_speed if self.phase in ("accelerate", "tracking", "approach") else 0,
            "stationary_position": target, "horizontal_error_m": dist(target[:2], obs.position[:2]) if target else None,
            "altitude_error_m": target[2]-obs.position[2] if target else None,
            "ground_speed_mps": hypot(*obs.velocity[:2]), "speed_trim_mps": self.speed_trim,
            "endpoint_along_m": sum((a-b)*t for a, b, t in zip(
                obs.position, target, self.path.evaluate(self.path.length).tangent))
            if target and (self.capture_pending or self.progress >= self.path.length) else None,
            "gate_valid": self.gate_valid, "settling_s": obs.time-self.settled_since if self.settled_since is not None else 0,
            "hover_seconds": self.boundary.seconds if self.boundary else None,
            "valid_hover_s": obs.time-self.hover_since if self.hover_since is not None else 0,
            "arrival_heading_rad": self.arrival_heading, "next_heading_rad": self.next_heading,
            "events": self.mixed_events,
        }
        return result

    def commit_captured_block(self):
        if not self.capture_pending:
            return
        self.capture_pending = False
        self.progress = self.path.length
        self.record("block_completed", block=self.block)
        while self.next_lap is not None and self.progress >= self.next_lap:
            self.laps += 1
            self.next_lap = next(self.lap_gates, None)
            self.events.append("lap_completed")
