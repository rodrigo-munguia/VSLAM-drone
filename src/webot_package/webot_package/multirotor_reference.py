"""Time-scheduled ENU references for the native unified cascade."""

from dataclasses import dataclass, replace
from math import dist, hypot, isfinite, radians

from .jerk_limited_trajectory import JerkLimitedTrajectory
from .multirotor_guidance import wrap


@dataclass(frozen=True)
class Reference:
    position: tuple
    velocity: tuple
    acceleration: tuple
    time: float
    sequence: int
    heading: float
    segment: str
    source_item: str
    progress: float
    phase: str


def ramp(t, duration):
    """Integral, velocity fraction and derivative of the cubic smoothstep."""
    u = max(0.0, min(1.0, t / duration))
    return duration * (u**3 - 0.5 * u**4), u*u*(3 - 2*u), 6*u*(1-u)/duration


class Schedule:
    """Analytic accelerate/cruise/brake schedule without a tracking-clock reset."""

    def __init__(self, path, speed):
        self.path, self.speed = path, speed
        self.ramp_time = 1.5 * speed / 0.85
        self.cruise_time = path.length / speed - self.ramp_time
        if self.cruise_time < 0:
            raise ValueError("path is too short for the requested cruise and reference ramp")
        self.duration = 2*self.ramp_time + self.cruise_time

    def sample(self, time):
        speed, ramp_time = self.speed, self.ramp_time
        if time < ramp_time:
            s, v, a = ramp(time, ramp_time)
            phase = "accelerate"
        elif time < ramp_time + self.cruise_time:
            s, v, a = time - ramp_time/2, 1, 0
            phase = "tracking"
        elif time < self.duration:
            remaining = self.duration - time
            integral, v, a = ramp(remaining, ramp_time)
            s, a = self.path.length/speed - integral, -a
            phase = "braking"
        else:
            return self.path.length, 0, 0, "terminal_hold"
        return min(self.path.length, s*speed), v*speed, a*speed, phase


def differentiate(sample, speed, acceleration):
    """Differentiate the common horizontal arc-length curve."""
    x, y = sample.tangent
    lateral = speed**2 * sample.curvature
    return (speed*x, speed*y, 0), (acceleration*x - lateral*y, acceleration*y + lateral*x, 0)


class ContinuousReference:
    """Physical acquisition, scheduling, actual progression and safe termination."""

    def __init__(self, path, profile, dt):
        self.path, self.dt = path, dt
        self.schedule = Schedule(path, profile.speed.target_mps)
        self.heading = radians(profile.heading.heading_deg)
        self.phase = "initial_hold"
        self.entry = path.evaluate(0)
        self.previous_time = None
        self.start = None
        self.motion = None
        self.anchor = None
        self.stop_velocity = None
        self.status = self.cause = None
        self.done = False
        self.settled_since = None
        self.progress = 0.0
        self.laps = 0
        self.segment = self.entry.segment_id
        self.events = []
        self.schedule_start = None
        self.projection = None
        self.lead = 0.0
        self.last_sample = self.entry
        self.gates = (path.offsets[i] + j * section.one_lap_length
                      for i, section in enumerate(path.sections) if section.closed
                      for j in range(1, section.laps + 1))
        self.next_lap = next(self.gates, None)

    def settle(self, time, condition, dwell):
        if not condition:
            self.settled_since = None
            return False
        if self.settled_since is None:
            self.settled_since = time
        return time - self.settled_since >= dwell

    def change(self, phase, time):
        self.phase, self.start, self.settled_since = phase, time, None
        self.events.append(phase)

    def stop(self, obs, status, cause):
        if self.phase != "abort_braking":
            self.status, self.cause = status, cause
            self.anchor, self.stop_velocity = obs.position, obs.velocity
            self.change("abort_braking", obs.time)

    def tick(self, obs, *, cancel=False, fault=None):
        time = obs.time
        self.events = []
        if self.done:
            return replace(self.final_reference, time=time, sequence=round(time/self.dt))
        if not all(map(isfinite, (time, *obs.position, *obs.velocity, *obs.attitude, obs.yaw_rate))):
            raise ValueError("nonfinite native observation")
        if self.previous_time is not None and abs(time - self.previous_time - self.dt) > 1e-7:
            fault = fault or "stale or missing observation boundary"
        self.previous_time = time
        if self.start is None:
            self.anchor = obs.position
            self.start = time
        if fault or cancel:
            self.stop(obs, "failed" if fault else "cancelled", fault or "operator request")
        if self.status is None and time > 180 + self.schedule.duration:
            self.stop(obs, "failed", "lifecycle timeout")
        zero = (0.0, 0.0, 0.0)
        position, velocity, accel = self.anchor, zero, zero
        sample = self.last_sample
        speed = hypot(*obs.velocity)
        if self.phase == "initial_hold" and time - self.start >= 3:
            target = (*self.anchor[:2], self.entry.position[2])
            self.motion = JerkLimitedTrajectory(self.anchor, target, v_max=1.2, a_max=0.6)
            self.change("takeoff", time)
        if self.phase in ("takeoff", "acquire"):
            state = self.motion.sample(time - self.start)
            position, velocity, accel = state.position, state.velocity, state.acceleration
            if self.settle(time, state.complete and dist(position, obs.position) < 0.45
                           and speed < 0.3 and abs(wrap(self.heading - obs.attitude[2])) < radians(3), 1):
                if self.phase == "takeoff":
                    self.motion = JerkLimitedTrajectory(position, self.entry.position, v_max=2.5, a_max=0.65)
                    self.change("acquire", time)
                else:
                    self.schedule_start = time
                    self.change("accelerate", time)
        if self.schedule_start is not None and self.phase != "abort_braking":
            s, v, a, phase = self.schedule.sample(time - self.schedule_start)
            if phase != self.phase:
                self.change(phase, time)
            sample = self.path.evaluate(s)
            self.last_sample = sample
            position = sample.position
            velocity, accel = differentiate(sample, v, a)
            self.lead = sum((p-q)*t for p, q, t in zip(position, obs.position, sample.tangent))
            lo = max(0, self.progress - 0.4)
            hi = min(self.path.length, self.progress + max(0.06, 2*speed*self.dt))
            self.projection = self.path.project(obs.position[:2], bounds=(lo, hi))
            actual = self.projection.sample
            forward = sum(value*t for value, t in zip(obs.velocity, actual.tangent))
            gate = sum((p-q)*t for p, q, t in zip(obs.position, actual.position, actual.tangent))
            if forward > 0 and (actual.s < hi or gate >= -1e-6):
                self.progress = max(self.progress, actual.s)
            if abs(self.lead) > 15 or self.projection.distance > 12:
                self.stop(obs, "failed", "tracking lead or projection corridor exceeded")
            elif phase == "terminal_hold" and self.settle(
                    time, self.progress >= self.path.length - 0.45
                    and dist(position, obs.position) < 0.45 and speed < 0.3, 2):
                self.progress = self.path.length
                self.status, self.done, self.cause = "complete", True, "physical terminal capture"
                self.events.append("mission_completed")
            actual_segment = self.path.evaluate(self.progress).segment_id
            if actual_segment != self.segment:
                self.segment = actual_segment
                self.events.append("segment_entered")
            while self.next_lap is not None and self.progress >= self.next_lap:
                self.laps += 1
                self.next_lap = next(self.gates, None)
                self.events.append("lap_completed")
        if self.phase == "abort_braking":
            duration = max(1, 1.5*hypot(*self.stop_velocity)/0.85)
            elapsed = min(duration, time - self.start)
            integral, fraction, derivative = ramp(elapsed, duration)
            position = tuple(p + v*(elapsed-integral) for p, v in zip(self.anchor, self.stop_velocity))
            velocity = tuple(v*(1-fraction) for v in self.stop_velocity)
            accel = tuple(-v*derivative for v in self.stop_velocity)
            if self.settle(time, elapsed == duration and speed < 0.3
                           and dist(position, obs.position) < 0.6, 2):
                self.done = True
                self.events.append("hold_established")
            elif time - self.start > duration + 15:
                self.status, self.done = "failed", True
                self.cause += "; hold did not settle"
        reference = Reference(position, velocity, accel, time, round(time/self.dt), self.heading,
                              sample.segment_id, sample.source_item_id, sample.s, self.phase)
        if self.done:
            self.final_reference = reference
        return reference
