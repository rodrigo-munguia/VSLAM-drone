"""Standalone, simulation-time SLAM payload geometry and mounting response."""

from dataclasses import dataclass
from math import atan2, cos, expm1, hypot, isfinite, pi, sin

ZERO = (0.0, 0.0, 0.0)
IDENTITY = (0.0, 0.0, 0.0, 1.0)
FORWARD = (1.0, 0.0, 0.0)
OPTICAL_FORWARD = (0.0, 0.0, 1.0)
RIGID = "rigid"
IDEAL = "ideal_stabilized"
APPROXIMATE = "approximate_stabilized"
FOLLOW = "follow_aircraft"
FIXED = "fixed_world"


def finite_scalar(value, name):
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a finite number")
    try:
        value = float(value)
    except OverflowError as error:
        raise ValueError(f"{name} must be a finite number") from error
    if not isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return value


def finite_vector(value, size, name):
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError(f"{name} requires {size} components")
    return tuple(finite_scalar(x, name) for x in value)


def _scale(v, factor):
    return tuple(x * factor for x in v)


def _unit(q):
    return _scale(q, 1 / hypot(*q))


def _canonical(q):
    # Positive scalar selects the short arc. Exact half-turns use a fixed axis sign.
    w = q[3]
    sign_component = w if w else next(x for x in q[:3] if x)
    return _scale(q, -1) if sign_component < 0 else q


def _multiply(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def _inverse(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def rotate(q, v):
    """Rotate a vector using a unit active XYZW quaternion."""
    return _multiply(_multiply(q, (*v, 0.0)), _inverse(q))[:3]


def _log(q):
    q = _canonical(q)
    length = hypot(*q[:3])
    factor = 2 * atan2(length, q[3]) / length if length > 1e-12 else 2.0
    return _scale(q[:3], factor)


def _exp(v):
    half = hypot(*v) / 2
    factor = sin(half) / (2 * half) if half > 1e-12 else 0.5
    return (*_scale(v, factor), cos(half))


def rotation_distance(a, b):
    """Shortest angular separation of two unit rotations, in radians."""
    return hypot(*_log(_multiply(_inverse(a), b)))


def _bounded(v, limit):
    length = hypot(*v)
    limited = length > limit
    return (_scale(v, limit / length) if limited else v), limited


@dataclass(frozen=True)
class Pose:
    position_m: tuple = ZERO
    quaternion_xyzw: tuple = IDENTITY

    def __post_init__(self):
        position = finite_vector(self.position_m, 3, "position")
        q = finite_vector(self.quaternion_xyzw, 4, "quaternion")
        if abs(hypot(*q) - 1.0) > 1e-6:
            raise ValueError("quaternion must be unit length")
        object.__setattr__(self, "position_m", position)
        object.__setattr__(self, "quaternion_xyzw", _canonical(_unit(q)))

    def compose(self, child):
        q = self.quaternion_xyzw
        translation = rotate(q, child.position_m)
        return Pose(tuple(a+b for a, b in zip(self.position_m, translation)),
                    _multiply(q, child.quaternion_xyzw))

    def inverse(self):
        q = _inverse(self.quaternion_xyzw)
        return Pose(rotate(q, _scale(self.position_m, -1)), q)


@dataclass(frozen=True)
class AircraftPose:
    time_s: float
    pose: Pose

    def __post_init__(self):
        time = finite_scalar(self.time_s, "simulation time")
        if time < 0 or not isinstance(self.pose, Pose):
            raise ValueError("aircraft sample requires nonnegative time and a Pose")
        object.__setattr__(self, "time_s", time)


@dataclass(frozen=True)
class SensorAssemblyConfig:
    id: str
    camera: Pose
    ahrs: Pose
    laser: Pose

    def __post_init__(self):
        if not all(isinstance(p, Pose) for p in (self.camera, self.ahrs, self.laser)):
            raise ValueError("sensor extrinsics must be Pose values")
        if self.ahrs != Pose():
            raise ValueError("V1 requires the payload AHRS to coincide with the payload frame")

    @property
    def range_initializer_compatible(self):
        """Only the existing initializer's emitter/beam geometry is classified here."""
        beam = rotate(self.laser.quaternion_xyzw, FORWARD)
        optical = rotate(self.camera.quaternion_xyzw, OPTICAL_FORWARD)
        return (hypot(*(a-b for a, b in zip(self.laser.position_m, self.camera.position_m))) <= 1e-9
                and hypot(*(a-b for a, b in zip(beam, optical))) <= 1e-9)


@dataclass(frozen=True)
class MountConfig:
    mode: str
    pivot: Pose
    payload_offset_m: tuple = ZERO
    heading_policy: str | None = None
    world_heading_rad: float | None = None
    initial_heading_fallback_rad: float | None = None
    response_time_s: float | None = None
    max_relative_rate_rad_s: float | None = None
    max_relative_travel_rad: float | None = None

    def __post_init__(self):
        if self.mode not in (RIGID, IDEAL, APPROXIMATE) or not isinstance(self.pivot, Pose):
            raise ValueError("unsupported mount mode or invalid pivot pose")
        object.__setattr__(self, "payload_offset_m",
                           finite_vector(self.payload_offset_m, 3, "payload offset"))
        if self.mode == RIGID:
            if any(x is not None for x in (self.heading_policy, self.world_heading_rad,
                                           self.initial_heading_fallback_rad)):
                raise ValueError("rigid mount does not accept heading parameters")
        elif self.heading_policy == FOLLOW:
            if self.world_heading_rad is not None:
                raise ValueError("aircraft-following heading does not accept world_heading_rad")
            if self.initial_heading_fallback_rad is not None:
                finite_scalar(self.initial_heading_fallback_rad, "initial heading fallback")
        elif self.heading_policy == FIXED:
            finite_scalar(self.world_heading_rad, "world heading")
            if self.initial_heading_fallback_rad is not None:
                raise ValueError("fixed world heading does not accept an initial fallback")
        else:
            raise ValueError("unsupported heading policy")
        limits = (self.response_time_s, self.max_relative_rate_rad_s, self.max_relative_travel_rad)
        if self.mode == APPROXIMATE:
            tau, rate, travel = (finite_scalar(x, "response limit") for x in limits)
            if not (tau > 0 and rate > 0 and 0 < travel < pi/2):
                raise ValueError("response time and rate must be positive and travel in (0, pi/2)")
        elif any(x is not None for x in limits):
            raise ValueError("response limits apply only to approximate stabilization")


@dataclass(frozen=True)
class PayloadConfig:
    id: str
    assembly: SensorAssemblyConfig
    mount: MountConfig

    def __post_init__(self):
        if not isinstance(self.assembly, SensorAssemblyConfig) or not isinstance(self.mount, MountConfig):
            raise ValueError("payload config requires a sensor assembly and mount")


@dataclass(frozen=True)
class PayloadSnapshot:
    aircraft: AircraftPose
    pivot: Pose
    relative_quaternion_xyzw: tuple
    desired_quaternion_xyzw: tuple
    payload: Pose
    ahrs: Pose
    camera: Pose
    laser: Pose
    beam_direction_enu: tuple
    target_error_rad: float
    relative_travel_rad: float
    relative_rate_rad_s: float | None
    travel_limited: bool
    rate_limited: bool
    heading_projection_unavailable: bool


@dataclass(frozen=True)
class PayloadState:
    config: PayloadConfig
    snapshot: PayloadSnapshot
    heading_rad: float | None


def _target(mount, aircraft, pivot, previous_heading):
    if mount.mode == RIGID:
        return pivot.quaternion_xyzw, None, False
    if mount.heading_policy == FIXED:
        heading, unavailable = mount.world_heading_rad, False
    else:
        east, north, _ = rotate(aircraft.pose.quaternion_xyzw, FORWARD)
        unavailable = hypot(east, north) <= 1e-8
        if unavailable:
            heading = previous_heading if previous_heading is not None else mount.initial_heading_fallback_rad
            if heading is None:
                raise ValueError("aircraft heading projection undefined at initialization")
        else:
            heading = atan2(north, east)
    return (0.0, 0.0, sin(heading/2), cos(heading/2)), heading, unavailable


def _advance(config, aircraft, previous=None):
    mount = config.mount
    pivot = aircraft.pose.compose(mount.pivot)
    target, heading, unavailable = _target(mount, aircraft, pivot, previous.heading_rad if previous else None)
    target = _canonical(_unit(target))
    relative = _multiply(_inverse(pivot.quaternion_xyzw), target)
    travel_limited = rate_limited = False
    rate = None
    if mount.mode == RIGID:
        relative = IDENTITY
    elif mount.mode == APPROXIMATE:
        vector, travel_limited = _bounded(_log(relative), mount.max_relative_travel_rad)
        relative = _exp(vector)
        if previous:
            dt = aircraft.time_s - previous.snapshot.aircraft.time_s
            old = previous.snapshot.relative_quaternion_xyzw
            error = _log(_multiply(_inverse(old), relative))
            change = _scale(error, -expm1(-dt / mount.response_time_s))
            change, rate_limited = _bounded(change, mount.max_relative_rate_rad_s * dt)
            relative = _multiply(old, _exp(change))

    relative = _canonical(_unit(relative))
    if previous:
        rate = rotation_distance(previous.snapshot.relative_quaternion_xyzw, relative) / (
            aircraft.time_s - previous.snapshot.aircraft.time_s)
        finite_scalar(rate, "relative mounting rate")
    payload = pivot.compose(Pose(rotate(relative, mount.payload_offset_m), relative))
    assembly = config.assembly
    ahrs = payload.compose(assembly.ahrs)
    camera = payload.compose(assembly.camera)
    laser = payload.compose(assembly.laser)
    snapshot = PayloadSnapshot(
        aircraft, pivot, relative, target, payload, ahrs, camera, laser,
        rotate(laser.quaternion_xyzw, FORWARD), rotation_distance(payload.quaternion_xyzw, target),
        rotation_distance(IDENTITY, relative), rate, travel_limited, rate_limited, unavailable)
    return PayloadState(config, snapshot, heading)


def initialize(config, aircraft):
    """Initialize at the mode's feasible target at the supplied epoch."""
    return _advance(config, aircraft)


def step(state, aircraft):
    """Evaluate a candidate using a strictly later simulation sample."""
    if aircraft.time_s <= state.snapshot.aircraft.time_s:
        raise ValueError("simulation time must increase")
    return _advance(state.config, aircraft, state)


def observe(state):
    """Read the existing immutable snapshot without advancing time."""
    return state.snapshot
