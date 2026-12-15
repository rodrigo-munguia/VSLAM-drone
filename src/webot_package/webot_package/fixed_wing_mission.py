"""Preflight and deterministic model-side records for fixed-wing Webots missions."""

from dataclasses import asdict, dataclass
from hashlib import sha256
from math import atan, atan2, ceil, cos
from pathlib import Path

from .environmental_wind import CALM, ConstantWind, wind_triangle
from .fixed_wing_guidance import GuidancePlan, GuidanceUpdate, initialize, prepare, wind_bank
from .fixed_wing_model import GRAVITY, Config, trim_state
from .mission_contract import Capabilities, ContractError, load_mission, load_profile, validate_semantics
from .mission_geometry import compile_mission


WORLD_ROOT = Path(__file__).resolve().parents[1] / "worlds"
REGISTRATION = "earth-aerial"
WORLD_HALF_WIDTHS = {
    "earth_aerial.wbt": 250.0,
    "earth_aerial_probe_20.wbt": 250.0,
    "earth_aerial_a3d0_380_extended.wbt": 500.0,
}
AIRFRAME_ALLOWANCE_M = 4.0
MIN_REFERENCE_Z_M = 40.0
EXECUTOR = Capabilities(
    platform="fixed_wing",
    guidance={"continuous_fixed_wing"},
    items={"line", "arc", "orbit", "circuit", "rounded_waypoints"},
    heading={"aircraft_managed"},
    speed={"air_total"},
    navigation_source={"simulator"},
    entry={"first_tangent"},
    terminal={"end_simulation"},
    cancel={"end_simulation"},
)


@dataclass(frozen=True)
class MissionRun:
    """Validated model initialization and reportable mission provenance."""

    plan: GuidancePlan
    initial: GuidanceUpdate
    mission_id: str
    mission_hash: str
    profile_hash: str
    environment: Path
    reference_bounds: tuple[tuple[float, float], ...]
    half_width: float

    @property
    def max_ticks(self) -> int:
        """Bound runs that fail to make sufficient progress."""
        ground_floor = self.plan.minimum_ground_speed_mps or self.plan.profile.speed.target_mps
        return ceil((2 * self.plan.path.length / ground_floor + 30)
                    / self.plan.aircraft.step_s)

    def metadata(self) -> dict:
        """Return configuration and identity for deterministic replay."""
        return {
            "record": "mission_metadata",
            "mission_id": self.mission_id,
            "profile_id": self.plan.profile.id,
            "mission_sha256": self.mission_hash,
            "profile_sha256": self.profile_hash,
            "environment": str(self.environment),
            "environment_sha256": sha256(self.environment.read_bytes()).hexdigest(),
            "registration": REGISTRATION,
            "altitude_datum": "world_up",
            "aircraft": asdict(self.plan.aircraft),
            "guidance_settings": asdict(self.plan.settings),
            "initial_state": asdict(self.initial.tracking.snapshot.state),
            "reference_bounds_m": self.reference_bounds,
            "terrain_half_width_m": self.half_width,
            "path_length_m": self.plan.path.length,
            "max_ticks": self.max_ticks,
        }


def _footprint(plan, half_width):
    lower = [float("inf")] * 3
    upper = [float("-inf")] * 3
    for segment in plan.path.segments:
        # Bound work before sampling. Any line or circular arc entirely inside
        # these square sites has length less than eight times their half-width.
        if segment.length > 8 * half_width:
            raise ValueError(f"{segment.source_item_id}: segment exceeds the supported site footprint")
        count = ceil(segment.length)
        for i in range(count + 1):
            position = segment.geometry.evaluate(segment.length * (i / count)).position
            for axis, value in enumerate(position):
                lower[axis] = min(lower[axis], value)
                upper[axis] = max(upper[axis], value)
    margin = plan.settings.track_distance_m + AIRFRAME_ALLOWANCE_M + 0.5
    if max(abs(value) for value in (*lower[:2], *upper[:2])) + margin > half_width:
        raise ValueError(f"mission footprint plus {margin:g} m corridor exceeds the existing Earth terrain")
    if lower[2] < MIN_REFERENCE_Z_M:
        raise ValueError(f"mission reference altitude must be at least {MIN_REFERENCE_Z_M:g} m world-up")
    return tuple(zip(lower, upper))


def load_run(mission_path: Path, profile_path: Path, environment: Path, aircraft: Config,
             *, wind: ConstantWind = CALM) -> MissionRun:
    """Resolve the A3b capability, geometry, envelope and registered site gates."""
    mission, profile = load_mission(mission_path), load_profile(profile_path)
    diagnostics = validate_semantics(mission, profile, EXECUTOR)
    if diagnostics:
        raise ContractError(diagnostics[0])
    compiled = compile_mission(mission)
    plan = prepare(compiled, profile, aircraft, wind=wind)
    environment = environment.resolve()
    if environment.parent != WORLD_ROOT.resolve() or environment.name not in WORLD_HALF_WIDTHS:
        raise ValueError("environment has no audited A3b Earth registration")
    if compiled.frame.registration != REGISTRATION:
        raise ValueError(f"environment registration requires {REGISTRATION!r}; "
                         f"mission declares {compiled.frame.registration!r}")
    if compiled.frame.altitude != "world_up":
        raise ValueError("mission mode requires world_up altitude; home-relative altitude is unresolved")
    if aircraft.step_s != 0.008:
        raise ValueError("mission mode requires the audited 8 ms Webots timestep")
    half_width = WORLD_HALF_WIDTHS[environment.name]
    bounds = _footprint(plan, half_width)

    entry = plan.path.evaluate(0.0)
    speed = profile.speed.target_mps
    gamma = atan(entry.dz_ds)
    bank = -atan(speed ** 2 * cos(gamma) * entry.curvature / GRAVITY)
    course = atan2(entry.tangent[1], entry.tangent[0])
    if wind.speed:
        triangle = wind_triangle(wind, speed, entry.tangent)
        bank, course = wind_bank(entry.curvature, triangle), triangle.air_course_rad
    state = trim_state(aircraft, position=entry.position, airspeed=speed,
                       air_course=course,
                       flight_path_angle=gamma, bank=bank)
    initial = initialize(plan, state)
    if initial.command is None:
        raise ValueError(f"initial guidance rejected: {initial.diagnostic}")
    return MissionRun(plan, initial, mission.id, sha256(mission_path.read_bytes()).hexdigest(),
                      sha256(profile_path.read_bytes()).hexdigest(), environment, bounds, half_width)


def decision_record(decision: GuidanceUpdate) -> dict:
    """Log every guidance decision without duplicating the aircraft snapshot."""
    tracking = decision.tracking
    return {
        "next_command": asdict(decision.command) if decision.command else None,
        "progress": asdict(decision.progress),
        "events": decision.events,
        "diagnostic": asdict(decision.diagnostic) if decision.diagnostic else None,
        "tracking": {
            "projection": asdict(tracking.projection),
            "course_error": tracking.course_error,
            "altitude_error": tracking.altitude_error,
            "bank_feedforward": tracking.bank_feedforward,
            "command_limits": tracking.command_limits,
            **({"wind_reference": tracking.wind_reference} if tracking.wind_reference else {}),
        } if tracking else None,
    }
