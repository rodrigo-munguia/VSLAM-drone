"""Deterministic, zero-wind fixed-wing kinematics in ENU and body FLU.

Angles are in radians, distances in meters, and time in seconds. Positive bank
lowers the right wing. Body pitch is positive nose-up. Rotation matrices are
row-major and map a body vector into world coordinates.
"""

from dataclasses import dataclass, fields, replace
from math import acos, asin, atan2, cos, hypot, isfinite, radians, sin, sqrt, tan
from typing import NamedTuple, Optional, Tuple


Vector3 = Tuple[float, float, float]
Rotation = Tuple[Vector3, Vector3, Vector3]
from .environmental_wind import CALM
from .fixed_wing_disturbance import advance_response, effective_flow


GRAVITY = 9.80665
MIN_CRUISE = 10.0
MAX_CRUISE = 25.0
MIN_LOAD = 0.25
TOLERANCE = 1e-10


class EnvelopeError(ValueError):
    """The initial state or a candidate step is outside the modeled envelope."""


@dataclass(frozen=True)
class Config:
    """Synthetic response and envelope parameters for a small fixed wing."""

    step_s: float = 0.008
    speed_tau_s: float = 2.0
    max_acceleration: float = 1.0
    bank_frequency: float = 2.0
    bank_damping: float = 0.9
    max_bank: float = radians(35.0)
    max_bank_rate: float = radians(45.0)
    bank_braking: float = radians(180.0)
    max_flight_path: float = radians(10.0)
    flight_path_tau_s: float = 1.0
    max_flight_path_rate: float = radians(10.0)
    max_pitch_rate: float = radians(20.0)
    alpha_tau_s: float = 0.8
    alpha_offset: float = radians(-1.0)
    alpha_gain: float = radians(4.0)
    max_alpha: float = radians(12.0)
    stall_speed: float = 8.0
    stall_margin: float = 1.2

    def __post_init__(self):
        """Validate the synthetic envelope and the intended timestep regime."""
        if not all(isfinite(getattr(self, field.name)) for field in fields(self)):
            raise ValueError("configuration must be finite")
        positive = (
            self.step_s, self.speed_tau_s, self.max_acceleration,
            self.bank_frequency, self.bank_damping, self.max_bank,
            self.max_bank_rate, self.bank_braking, self.max_flight_path,
            self.flight_path_tau_s, self.max_flight_path_rate,
            self.max_pitch_rate, self.alpha_tau_s, self.max_alpha,
            self.stall_speed,
        )
        if min(positive) <= 0.0 or self.alpha_gain < 0.0:
            raise ValueError("response constants and limits must be positive")
        if self.stall_margin <= 1.0 or self.protected_speed > MIN_CRUISE:
            raise ValueError("stall settings must admit 10 m/s level trim with margin")
        if (self.max_bank > radians(35.0)
                or self.max_flight_path > radians(10.0)
                or self.max_alpha > radians(15.0)):
            raise ValueError("attitude limits exceed the shallow-flight domain")
        # Bound the bank contribution to pitch so that holding gamma and alpha
        # always leaves a feasible pitch-rate option.
        bank_pitch_bound = (
            self.max_bank_rate * sin(self.max_bank) * sin(self.max_alpha)
            / cos(self.max_flight_path + self.max_alpha)
        )
        if bank_pitch_bound > self.max_pitch_rate:
            raise ValueError("bank-rate limit is incompatible with the pitch-rate limit")
        fastest_time = min(
            self.speed_tau_s, self.flight_path_tau_s, self.alpha_tau_s,
            1.0 / self.bank_frequency, 1.0 / (2.0 * self.bank_damping * self.bank_frequency),
        )
        if self.step_s > 0.25 * fastest_time:
            raise ValueError("step is too large for the configured response constants")

    @property
    def protected_speed(self) -> float:
        """Return the one-g stall speed including the configured margin."""
        return self.stall_speed * self.stall_margin


@dataclass(frozen=True)
class Command:
    """Hold target airspeed, wind-axis bank and flight-path angle for a step."""

    airspeed: float = 15.0
    bank: float = 0.0
    flight_path_angle: float = 0.0

    def __post_init__(self):
        """Reject non-finite targets before they enter the integrator."""
        if not all(isfinite(value) for value in
                   (self.airspeed, self.bank, self.flight_path_angle)):
            raise ValueError("commands must be finite")


@dataclass(frozen=True)
class State:
    """Integrated state. Air course is unwrapped counterclockwise from east."""

    position: Vector3
    airspeed: float
    air_course: float
    flight_path_angle: float
    bank: float
    bank_rate: float
    alpha: float
    time_s: float = 0.0


@dataclass(frozen=True)
class Snapshot:
    """State and derived diagnostics at the same simulation instant.

    Rates and loading are instantaneous under the accompanying command. Only
    bank_rate is a state; pitch_rate is nose-up Euler pitch rate, not gyro q.
    stall_ratio is V / (reference stall speed * sqrt(effective load)).
    """

    state: State
    ground_velocity: Vector3
    ground_course: float
    orientation: Rotation
    body_heading: float
    body_roll: float
    body_pitch: float
    effective_load: float
    stall_ratio: float
    stall_margin_ok: bool
    airspeed_rate: float
    air_course_rate: float
    flight_path_rate: float
    body_pitch_rate: float
    limitations: Tuple[str, ...]


class _Rates(NamedTuple):
    position: Vector3
    speed: float
    course: float
    flight_path: float
    bank: float
    bank_rate: float
    pitch: float
    load: float
    limitations: Tuple[str, ...]


def _clip(value, lower, upper):
    return min(max(value, lower), upper)


def _trim_alpha(config, speed, load):
    return config.alpha_offset + config.alpha_gain * load * (15.0 / speed) ** 2


def _validate_state(config, state, stage):
    values = (state.airspeed, state.air_course, state.flight_path_angle, state.bank,
              state.bank_rate, state.alpha, state.time_s)
    if (len(state.position) != 3
            or not all(isfinite(value) for value in (*state.position, *values))):
        raise EnvelopeError(f"{stage}: state requires a finite ENU position and finite scalars")
    if state.time_s < 0.0 or not MIN_CRUISE - TOLERANCE <= state.airspeed <= MAX_CRUISE + TOLERANCE:
        raise EnvelopeError(f"{stage}: time or airspeed outside the modeled domain")
    limits = (
        (state.flight_path_angle, config.max_flight_path, "flight-path angle"),
        (state.bank, config.max_bank, "bank"),
        (state.bank_rate, config.max_bank_rate, "bank rate"),
        (state.alpha, config.max_alpha, "angle of attack"),
    )
    for value, limit, name in limits:
        if abs(value) > limit + TOLERANCE:
            raise EnvelopeError(f"{stage}: {name} outside the modeled envelope")
    # Reject entries that would need unloading merely to hold current bank.
    if state.airspeed + TOLERANCE < config.protected_speed * sqrt(
        cos(state.flight_path_angle) / cos(state.bank)
    ):
        raise EnvelopeError(f"{stage}: airspeed too low for the current bank")


def trim_state(
    config: Config, *, position: Vector3, airspeed: float = 15.0,
    air_course: float = 0.0, flight_path_angle: float = 0.0, bank: float = 0.0,
) -> State:
    """Create a steady airborne state, with bank and path angle held at trim."""
    state = State(tuple(position), airspeed, air_course, flight_path_angle, bank, 0.0, 0.0)
    _validate_state(config, state, "initialization")
    load = cos(flight_path_angle) / cos(bank)
    alpha = _clip(_trim_alpha(config, airspeed, load), -config.max_alpha, config.max_alpha)
    return State(state.position, airspeed, air_course, flight_path_angle, bank, 0.0, alpha)


def _bank_limit(config, speed, cos_path):
    # The ratio entering acos is nonnegative. Saturating at 1 represents
    # wings-level-only authority at the protected one-g airspeed.
    return min(config.max_bank, acos(min(1.0, cos_path * (config.protected_speed / speed) ** 2)))


def _bank_acceleration(config, state, target, travel, limitations):
    rate = state.bank_rate
    frequency = config.bank_frequency
    desired = frequency ** 2 * (target - state.bank) - 2.0 * config.bank_damping * frequency * rate
    braking = config.bank_braking
    # Bound acceleration smoothly as the bank-rate limits approach.
    gain = 1.0 / max(0.08, 4.0 * config.step_s)
    low = max(-braking, gain * (-config.max_bank_rate - rate))
    high = min(braking, gain * (config.max_bank_rate - rate))

    # When rolling outward, keep the remaining travel above the distance
    # needed to stop at the configured angular braking acceleration.
    if rate != 0.0:
        direction = 1.0 if rate > 0.0 else -1.0
        remaining = travel - direction * state.bank
        reserve = remaining - rate ** 2 / (2.0 * braking)
        if reserve < -TOLERANCE:
            raise EnvelopeError("insufficient bank travel to stop the current roll")
        outward_limit = braking * (gain * reserve / abs(rate) - 1.0)
        if rate > 0.0:
            high = min(high, outward_limit)
        else:
            low = max(low, -outward_limit)
    if low > high + TOLERANCE:
        raise EnvelopeError("bank rate and remaining travel require incompatible acceleration")
    acceleration = _clip(desired, low, high)
    if acceleration != desired:
        limitations.append("bank_response")
    return acceleration


def _response(config, state, command):
    speed = state.airspeed
    bank = state.bank
    path = state.flight_path_angle
    alpha = state.alpha
    cos_path, cos_bank = cos(path), cos(bank)
    limitations = []

    speed_target = _clip(command.airspeed, MIN_CRUISE, MAX_CRUISE)
    bank_target = _clip(command.bank, -config.max_bank, config.max_bank)
    path_target = _clip(command.flight_path_angle, -config.max_flight_path, config.max_flight_path)
    for target, requested, name in (
        (speed_target, command.airspeed, "airspeed_command"),
        (bank_target, command.bank, "bank_command"),
        (path_target, command.flight_path_angle, "flight_path_command"),
    ):
        if target != requested:
            limitations.append(name)

    travel = _bank_limit(config, speed, cos_path)
    command_travel = _bank_limit(config, min(speed, speed_target), cos_path)
    protected_bank = _clip(bank_target, -command_travel, command_travel)
    if protected_bank != bank_target:
        limitations.append("stall_bank")
    bank_acceleration = _bank_acceleration(config, state, protected_bank, travel, limitations)

    requested_speed_rate = (speed_target - speed) / config.speed_tau_s
    speed_rate = _clip(requested_speed_rate, -config.max_acceleration, config.max_acceleration)
    if speed_rate != requested_speed_rate:
        limitations.append("longitudinal_acceleration")
    if speed_rate < 0.0:
        stopping_bank = abs(bank + state.bank_rate * abs(state.bank_rate)
                            / (2.0 * config.bank_braking))
        reserved_bank = max(abs(bank), stopping_bank)
        # Reserve enough speed to hold the greater bank in level flight.
        speed_floor = config.protected_speed / sqrt(cos(reserved_bank))
        allowed = max(0.0, (speed - speed_floor) / config.speed_tau_s)
        if speed_rate < -allowed:
            speed_rate = -allowed
            limitations.append("stall_deceleration")

    # The forward column of R_WB gives sin(pitch). Differentiate it to
    # allocate actual Euler pitch-rate authority to gamma, then alpha.
    cos_alpha, sin_alpha = cos(alpha), sin(alpha)
    sin_path = sin(path)
    up_forward = sin_path * cos_alpha + cos_path * cos_bank * sin_alpha
    cos_pitch = sqrt(1.0 - up_forward ** 2)
    bank_pitch = -cos_path * sin(bank) * sin_alpha * state.bank_rate / cos_pitch
    path_to_pitch = (cos_path * cos_alpha - sin_path * cos_bank * sin_alpha) / cos_pitch
    alpha_to_pitch = (cos_path * cos_bank * cos_alpha - sin_path * sin_alpha) / cos_pitch
    desired_path_rate = (path_target - path) / config.flight_path_tau_s
    path_rate = _clip(desired_path_rate, -config.max_flight_path_rate, config.max_flight_path_rate)
    if path_rate != desired_path_rate:
        limitations.append("flight_path_rate")
    minimum_path_rate = GRAVITY * (MIN_LOAD * cos_bank - cos_path) / speed
    maximum_path_rate = GRAVITY * (
        (speed / config.protected_speed) ** 2 * cos_bank - cos_path
    ) / speed
    safe_path_rate = _clip(path_rate, minimum_path_rate, max(0.0, maximum_path_rate))
    if safe_path_rate != path_rate:
        limitations.append("stall_or_load_flight_path")
    path_rate = _clip(safe_path_rate, (-config.max_pitch_rate - bank_pitch) / path_to_pitch,
                      (config.max_pitch_rate - bank_pitch) / path_to_pitch)

    normal = GRAVITY * cos_path + speed * path_rate
    load = normal / (GRAVITY * cos_bank)
    trim_alpha = _trim_alpha(config, speed, load)
    alpha_target = _clip(trim_alpha, -config.max_alpha, config.max_alpha)
    if alpha_target != trim_alpha:
        limitations.append("alpha_trim")
    desired_alpha_rate = (alpha_target - alpha) / config.alpha_tau_s
    remaining_pitch = bank_pitch + path_to_pitch * path_rate
    alpha_rate = _clip(desired_alpha_rate, (-config.max_pitch_rate - remaining_pitch) / alpha_to_pitch,
                       (config.max_pitch_rate - remaining_pitch) / alpha_to_pitch)
    if path_rate != safe_path_rate or alpha_rate != desired_alpha_rate:
        limitations.append("body_pitch_rate")
    if load < MIN_LOAD - TOLERANCE or speed + TOLERANCE < config.protected_speed * sqrt(load):
        raise EnvelopeError("effective load or stall margin outside the modeled envelope")
    forward = speed * cos_path
    return _Rates(
        (forward * cos(state.air_course), forward * sin(state.air_course), speed * sin(path)),
        speed_rate, -normal * tan(bank) / forward, path_rate,
        state.bank_rate, bank_acceleration, remaining_pitch + alpha_to_pitch * alpha_rate,
        load, tuple(limitations),
    )


def _body_pitch(path, bank, alpha):
    return asin(sin(path) * cos(alpha) + cos(path) * cos(bank) * sin(alpha))


def _advance(config, state, rates, interval, wind=CALM):
    path = state.flight_path_angle + interval * rates.flight_path
    bank = state.bank + interval * rates.bank
    # Use composed pitch as the integration coordinate for alpha. Integrating
    # its bounded derivative also bounds the finite pitch change across a tick.
    start_pitch = _body_pitch(state.flight_path_angle, state.bank, state.alpha)
    pitch = start_pitch + interval * rates.pitch
    pitch_travel = interval * config.max_pitch_rate
    lower = max(_body_pitch(path, bank, -config.max_alpha), start_pitch - pitch_travel)
    upper = min(_body_pitch(path, bank, config.max_alpha), start_pitch + pitch_travel)
    if lower > upper:
        raise EnvelopeError("pitch rate and angle-of-attack travel are incompatible")
    bounded_pitch = _clip(pitch, lower, upper)
    a, b = sin(path), cos(path) * cos(bank)
    # Invert sin(pitch) = a*cos(alpha) + b*sin(alpha) on the shallow-flight branch.
    alpha = asin(sin(bounded_pitch) / hypot(a, b)) - atan2(a, b)
    result = State(
        tuple(p + interval * v for p, v in zip(state.position, wind.ground_velocity(rates.position))),
        state.airspeed + interval * rates.speed,
        state.air_course + interval * rates.course,
        path,
        bank,
        state.bank_rate + interval * rates.bank_rate,
        alpha,
        state.time_s + interval,
    )
    return result, abs(bounded_pitch - pitch) > TOLERANCE


def _orientation(state):
    course, path, bank, alpha = state.air_course, state.flight_path_angle, state.bank, state.alpha
    c, s = cos(course), sin(course)
    g, h = cos(path), sin(path)
    m, n = cos(bank), sin(bank)
    a, b = cos(alpha), sin(alpha)
    # Columns of Rz(course) Ry(-path) Rx(bank), followed by Ry(-alpha).
    forward = (c * g, s * g, h)
    left = (-c * h * n - s * m, -s * h * n + c * m, g * n)
    up = (-c * h * m + s * n, -s * h * m - c * n, g * m)
    return tuple((a * x + b * z, y, -b * x + a * z) for x, y, z in zip(forward, left, up))


def _snapshot(config, state, rates, limitations, wind=CALM):
    rotation = _orientation(state)
    east, north, up = rotation
    velocity = wind.ground_velocity(rates.position)
    stall_ratio = state.airspeed / (config.stall_speed * sqrt(rates.load))
    return Snapshot(
        state, velocity, atan2(velocity[1], velocity[0]), rotation,
        atan2(north[0], east[0]), atan2(up[1], up[2]), atan2(up[0], hypot(east[0], north[0])),
        rates.load, stall_ratio, stall_ratio >= config.stall_margin - TOLERANCE,
        rates.speed, rates.course, rates.flight_path, rates.pitch, limitations,
    )


def observe(config: Config, state: State, command: Command, *, wind=CALM) -> Snapshot:
    """Evaluate instantaneous pose and command-dependent diagnostics without advancing."""
    _validate_state(config, state, "observation")
    rates = _response(config, state, command)
    return _snapshot(config, state, rates, rates.limitations, wind)


def step(
    config: Config, state: State, command: Command, *, interval_s: Optional[float] = None, wind=CALM,
) -> Snapshot:
    """Advance one midpoint step. A shorter interval can end an exact-time test.

    An infeasible input or stage raises without changing the supplied state.
    Limitations include any response limits active at start, midpoint or end.
    """
    interval = config.step_s if interval_s is None else interval_s
    if not isfinite(interval) or not 0.0 < interval <= config.step_s:
        raise ValueError("step interval must be finite, positive and at most the configured step")
    stage = "step start"
    try:
        _validate_state(config, state, stage)
        start = _response(config, state, command)
        stage = "midpoint"
        midpoint, midpoint_limited = _advance(config, state, start, interval / 2.0, wind)
        _validate_state(config, midpoint, stage)
        middle = _response(config, midpoint, command)
        stage = "step end"
        result, end_limited = _advance(config, state, middle, interval, wind)
        _validate_state(config, result, stage)
        end = _response(config, result, command)
    except EnvelopeError as error:
        raise EnvelopeError(f"{stage} from t={state.time_s:.9g} s: {error}") from error
    travel = ("pitch_or_alpha_travel",) if midpoint_limited or end_limited else ()
    limitations = tuple(dict.fromkeys(
        (*start.limitations, *middle.limitations, *end.limitations, *travel)
    ))
    return _snapshot(config, result, end, limitations, wind)


def _biased_command(config, state, command):
    return Command(command.airspeed, command.bank + state.bank_bias,
                   command.flight_path_angle + state.path_bias) if config else command


def _realized_flow(config, state, rates, flow, forcing, profile_max):
    ground = flow.ground_velocity(rates.position)
    actual = tuple(v-w for v,w in zip(ground,forcing.total))
    speed = hypot(*actual)
    gamma = atan2(actual[2], hypot(*actual[:2]))
    body_forward, body_left, body_up = (
        sum(x * y for x, y in zip(actual, axis)) for axis in zip(*_orientation(state)))
    alpha = atan2(-body_up, body_forward)
    sideslip = atan2(body_left, hypot(body_forward, body_up))
    maximum = MAX_CRUISE if profile_max is None else min(MAX_CRUISE, profile_max)
    if (not all(map(isfinite, (*actual, *ground))) or not MIN_CRUISE <= speed <= maximum + TOLERANCE
            or abs(gamma) > config.max_flight_path + TOLERANCE
            or abs(alpha) > config.max_alpha + TOLERANCE
            or speed + TOLERANCE < config.protected_speed*sqrt(rates.load)):
        raise EnvelopeError("disturbance_air_envelope: realized airspeed, flight path, apparent alpha or stall margin invalid")
    return actual, speed, gamma, alpha, sideslip


def _disturbed_observation(config, state, rates, flow, forcing, response, saturation, maximum, limits):
    actual, speed, gamma, alpha, sideslip = _realized_flow(config, state, rates, flow, forcing, maximum)
    snap = _snapshot(config,state,rates,limits,flow)
    ratio = speed/(config.stall_speed*sqrt(rates.load))
    # The snapshot's pose state remains the bounded response/trim state.
    # Its realized stall diagnostic uses the ambient-relative velocity.
    snap = replace(snap, stall_ratio=ratio, stall_margin_ok=ratio >= config.stall_margin - TOLERANCE)
    return snap, {
        "mean_wind_enu_mps": forcing.mean, "gust_enu_mps": forcing.gust,
        "turbulence_enu_mps": forcing.turbulence, "wind_enu_mps": forcing.total,
        "effective_advection_enu_mps": flow.enu, "nominal_air_velocity_enu_mps": rates.position,
        "air_velocity_enu_mps": actual, "ground_velocity_enu_mps": snap.ground_velocity,
        "actual_airspeed_mps": speed, "actual_air_course_rad": atan2(actual[1],actual[0]),
        "actual_flight_path_rad": gamma, "apparent_alpha_rad": alpha, "apparent_sideslip_rad": sideslip,
        "filtered_advection_enu_mps": response.advection,
        "bank_bias_rad": response.bank_bias, "flight_path_bias_rad": response.path_bias,
        "response_saturation": saturation,
    }


def observe_disturbed(config, state, command, timeline, response_config, response, maximum=None):
    _validate_state(config,state,"disturbed observation")
    forcing = timeline.at(state.time_s)
    rates = _response(config,state,_biased_command(response_config,response,command))
    return _disturbed_observation(config,state,rates,effective_flow(response_config,response,forcing),
                                  forcing,response,(),maximum,rates.limitations)


def step_disturbed(config, state, command, timeline, response_config, response, maximum=None):
    """Midpoint propagation with separate immutable forcing and response state."""
    dt = config.step_s
    _validate_state(config,state,"disturbed step start")
    start_forcing = timeline.at(state.time_s)
    start_flow = effective_flow(response_config,response,start_forcing)
    start = _response(config,state,_biased_command(response_config,response,command))
    _realized_flow(config,state,start,start_flow,start_forcing,maximum)

    midpoint_response, mid_saturation = advance_response(
        response_config,response,start_forcing,state.air_course,dt/2)
    midpoint, mid_limited = _advance(config,state,start,dt/2,start_flow)
    _validate_state(config,midpoint,"disturbed midpoint")
    mid_forcing = timeline.at(midpoint.time_s)
    mid_flow = effective_flow(response_config,midpoint_response,mid_forcing)
    middle = _response(config,midpoint,_biased_command(response_config,midpoint_response,command))
    _realized_flow(config,midpoint,middle,mid_flow,mid_forcing,maximum)

    final_response, end_saturation = advance_response(
        response_config,response,mid_forcing,midpoint.air_course,dt)
    final, final_limited = _advance(config,state,middle,dt,mid_flow)
    _validate_state(config,final,"disturbed step end")
    final_forcing = timeline.at(final.time_s)
    final_rates = _response(config,final,_biased_command(response_config,final_response,command))
    limits = tuple(dict.fromkeys((*start.limitations,*middle.limitations,*final_rates.limitations,
                                  *(("pitch_or_alpha_travel",) if mid_limited or final_limited else ()))))
    saturation = tuple(dict.fromkeys((*mid_saturation,*end_saturation)))
    snapshot, diagnostic = _disturbed_observation(
        config,final,final_rates,effective_flow(response_config,final_response,final_forcing),
        final_forcing,final_response,saturation,maximum,limits)
    diagnostic["integrated_midpoint_ground_velocity_enu_mps"] = mid_flow.ground_velocity(middle.position)
    return snapshot, final_response, diagnostic
