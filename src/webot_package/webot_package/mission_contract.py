"""Strict JSON authoring and executor-capability checks for aerial missions."""

from __future__ import annotations

from dataclasses import dataclass, fields
import json
from math import isfinite
from pathlib import Path
from typing import Callable, TypeAlias


# Canonical parameter values contain only scalars and tuples.
ItemValue: TypeAlias = "str | bool | int | float | tuple[ItemValue, ...]"


@dataclass(frozen=True)
class Diagnostic:
    """Machine-readable location and explanation of a contract failure."""

    code: str
    path: str
    message: str
    item_id: str | None = None
    required_capability: str | None = None


class ContractError(ValueError):
    """One structural failure from a mission or profile loader."""

    def __init__(self, diagnostic: Diagnostic):
        self.diagnostic = diagnostic
        super().__init__(f"{diagnostic.code} at {diagnostic.path}: {diagnostic.message}")


@dataclass(frozen=True)
class Frame:
    """Named local ENU registration and explicit altitude datum."""

    registration: str
    altitude: str


@dataclass(frozen=True)
class Item:
    """Tagged authoring item with ordered, immutable, normalized parameters."""

    id: str
    type: str
    parameters: tuple[tuple[str, ItemValue], ...]
    segments: tuple[Item, ...] = ()

    def parameter(self, name: str) -> ItemValue:
        """Look up a normalized parameter by its JSON field name."""
        for key, value in self.parameters:
            if key == name:
                return value
        raise KeyError(name)


@dataclass(frozen=True)
class Mission:
    """Platform-independent geography and ordered authoring items."""

    schema_version: int
    id: str
    frame: Frame
    items: tuple[Item, ...]


@dataclass(frozen=True)
class Heading:
    """Heading policy with degrees counterclockwise from east when fixed."""

    type: str
    heading_deg: float | None = None


@dataclass(frozen=True)
class Speed:
    """Typed speed target and optional maximum, both in meters per second."""

    kind: str
    target_mps: float
    max_mps: float | None = None


@dataclass(frozen=True)
class ExecutionProfile:
    """Selection of one platform and its execution policies."""

    profile_version: int
    id: str
    platform: str
    guidance: str
    heading: Heading
    speed: Speed
    navigation_source: str
    entry: str
    terminal: str
    cancel: str


@dataclass(frozen=True)
class Capabilities:
    """Operations declared by the intended executor for one platform."""

    platform: str
    guidance: frozenset[str]
    items: frozenset[str]
    heading: frozenset[str]
    speed: frozenset[str]
    navigation_source: frozenset[str]
    entry: frozenset[str]
    terminal: frozenset[str]
    cancel: frozenset[str]

    def __post_init__(self):
        """Snapshot caller-owned collections so the record stays immutable."""
        for field in fields(self):
            if field.name != "platform":
                object.__setattr__(self, field.name, frozenset(getattr(self, field.name)))


@dataclass(frozen=True)
class _Object:
    pairs: list


def _fail(code, path, message, item_id=None):
    raise ContractError(Diagnostic(code, path, message, item_id))


def _read(path):
    try:
        raw = json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_Object)
    except (ValueError, RecursionError) as error:
        _fail("invalid_json", "$", str(error))
    try:
        return _decode(raw, "$")
    except RecursionError:
        _fail("invalid_json", "$", "JSON nesting exceeds the parser limit")


def _decode(value, path, item_id=None):
    """Preserve duplicate keys until their complete location is available."""
    if isinstance(value, _Object):
        if path.startswith("$.items["):
            identifier = next((v for k, v in value.pairs if k == "id"), None)
            if isinstance(identifier, str):
                item_id = identifier
        result = {}
        for key, member in value.pairs:
            child = f"{path}.{key}"
            if key in result:
                _fail("duplicate_key", child, f"Duplicate key {key!r}.", item_id)
            result[key] = _decode(member, child, item_id)
        return result
    if isinstance(value, list):
        return [_decode(member, f"{path}[{i}]", item_id) for i, member in enumerate(value)]
    if type(value) is float and not isfinite(value):
        _fail("nonfinite_number", path, "Expected a finite number.", item_id)
    return value


def _object(value, path, item_id=None):
    if not isinstance(value, dict):
        _fail("invalid_type", path, "Expected an object.", item_id)
    return value


def _keys(value, path, required, optional=(), item_id=None):
    _object(value, path, item_id)
    extras = sorted(value.keys() - set(required) - set(optional))
    if extras:
        _fail("unknown_field", f"{path}.{extras[0]}", "Field is not defined in V1.", item_id)
    for key in required:
        if key not in value:
            _fail("missing_field", f"{path}.{key}", "Required field is missing.", item_id)


def _text(value, path, item_id=None):
    if not isinstance(value, str):
        _fail("invalid_type", path, "Expected a string.", item_id)
    if not value or value.strip() != value:
        _fail("invalid_value", path, "Expected a nonempty string without edge whitespace.", item_id)
    return value


def _choice(value, path, choices, item_id=None):
    result = _text(value, path, item_id)
    if result not in choices:
        _fail("invalid_value", path, f"Expected one of: {', '.join(choices)}.", item_id)
    return result


def _boolean(value, path, item_id=None):
    if type(value) is not bool:
        _fail("invalid_type", path, "Expected a boolean.", item_id)
    return value


def _version(document, field):
    _object(document, "$")
    path = f"$.{field}"
    if field not in document:
        _fail("missing_field", path, "Required field is missing.")
    version = document[field]
    if type(version) is not int or version != 1:
        _fail("unsupported_version", path, "Expected integer version 1.")
    return version


def _number(value, path, item_id=None):
    if type(value) not in (int, float):
        _fail("invalid_type", path, "Expected a number.", item_id)
    try:
        result = float(value)
    except OverflowError:
        _fail("nonfinite_number", path, "Number exceeds the finite float range.", item_id)
    return result if result else 0.0


def _positive(value, path, item_id=None):
    result = _number(value, path, item_id)
    if result <= 0:
        _fail("invalid_range", path, "Expected a positive number.", item_id)
    return result


def _laps(value, path, item_id=None):
    if type(value) is not int:
        _fail("invalid_type", path, "Expected an integer lap count.", item_id)
    if value < 1:
        _fail("invalid_range", path, "Expected at least one lap.", item_id)
    return value


def _array(value, path, item_id=None, *, minimum=1):
    if not isinstance(value, list):
        _fail("invalid_type", path, "Expected an array.", item_id)
    if len(value) < minimum:
        _fail("invalid_range", path, f"Expected at least {minimum} entries.", item_id)
    return value


def _vector(value, path, item_id, *, size):
    if not isinstance(value, list):
        _fail("invalid_type", path, "Expected a numeric coordinate array.", item_id)
    if len(value) != size:
        _fail("invalid_dimension", path, f"Expected exactly {size} components.", item_id)
    return tuple(_number(component, f"{path}[{i}]", item_id) for i, component in enumerate(value))


def _xy(value, path, item_id):
    return _vector(value, path, item_id, size=2)


def _xyz(value, path, item_id):
    return _vector(value, path, item_id, size=3)


def _vertices(value, path, item_id):
    return tuple(_xyz(vertex, f"{path}[{i}]", item_id)
                 for i, vertex in enumerate(_array(value, path, item_id, minimum=2)))


def _arrival(value, path, item_id):
    return _choice(value, path, ("stop", "fly_through"), item_id)


def _direction(value, path, item_id):
    return _choice(value, path, ("cw", "ccw"), item_id)


def _sweep(value, path, item_id):
    degrees = _number(value, path, item_id)
    if not 0 < abs(degrees) < 360:
        _fail("invalid_range", path, "Use a nonzero sweep smaller than 360°; use orbit for a full turn.",
              item_id)
    return degrees


# Fixed field order also defines the order of normalized parameter pairs.
_ITEM_FIELDS: dict[str, tuple[tuple[str, Callable], ...]] = {
    "waypoint": (("enu", _xyz), ("arrival", _arrival)),
    "line": (("from", _xyz), ("to", _xyz)),
    "arc": (("center_xy", _xy), ("radius_m", _positive), ("start_deg", _number),
            ("sweep_deg", _sweep), ("z_m", _xy)),
    "orbit": (("center_xy", _xy), ("radius_m", _positive), ("start_deg", _number),
              ("direction", _direction), ("laps", _laps), ("z_m", _number)),
    "circuit": (("laps", _laps),),
    "rounded_waypoints": (("closed", _boolean), ("laps", _laps), ("radius_m", _positive),
                          ("vertices", _vertices)),
    "hover": (("at", _xyz), ("seconds", _positive)),
}

_DEFERRED_ITEMS = {
    "spline", "survey", "lawnmower", "corridor_scan", "figure_eight", "racetrack",
    "spiral", "helix", "repeat", "branch", "speed_change", "altitude_profile",
    "rotate_in_place", "vertical_takeoff", "vertical_land",
    "fixed_wing_takeoff", "fixed_wing_land", "vtol_transition",
}
_VERTICAL_ACTIONS = {"vertical_takeoff", "vertical_land"}
_ACTION_GEOMETRY = (("from", _xyz), ("to", _xyz))
_DEFERRED_FIELDS = {
    "vertical_takeoff": _ACTION_GEOMETRY,
    "vertical_land": _ACTION_GEOMETRY,
    "vtol_transition": (("to_mode", _text), *_ACTION_GEOMETRY),
}
_DEFERRED_HEADINGS = ("explicit", "look_at")

_GUIDANCE = {
    "multirotor": ("stop_and_go", "continuous_holonomic"),
    "fixed_wing": ("continuous_fixed_wing",),
}
_SPEED = {"multirotor": "ground_horizontal", "fixed_wing": "air_total"}
_HEADING = {
    "multirotor": ("fixed", "path_tangent", "aircraft_managed"),
    "fixed_wing": ("aircraft_managed",),
}


def _item(value, path, seen, *, segment=False):
    _object(value, path)
    item_id = _text(value.get("id"), f"{path}.id") if "id" in value else None
    for key in ("id", "type"):
        if key not in value:
            _fail("missing_field", f"{path}.{key}", "Required field is missing.", item_id)
    kind = _text(value["type"], f"{path}.type", item_id)
    if kind not in _ITEM_FIELDS and kind not in _DEFERRED_ITEMS:
        _fail("unknown_item_type", f"{path}.type", f"Unknown mission item {kind!r}.", item_id)
    if segment and kind not in ("line", "arc"):
        _fail("invalid_segment_type", f"{path}.type", "Circuit segments must be line or arc.", item_id)
    if item_id in seen:
        _fail("duplicate_id", f"{path}.id", f"Item ID {item_id!r} already used at {seen[item_id]}.",
              item_id)
    seen[item_id] = f"{path}.id"

    rules = _ITEM_FIELDS.get(kind, _DEFERRED_FIELDS.get(kind, ()))
    child_keys = ("segments",) if kind == "circuit" else ()
    _keys(value, path, ("id", "type", *(name for name, _ in rules), *child_keys), item_id=item_id)
    parameters = tuple((name, reader(value[name], f"{path}.{name}", item_id))
                       for name, reader in rules)
    children = ()
    if kind == "circuit":
        children = tuple(_item(child, f"{path}.segments[{i}]", seen, segment=True)
                         for i, child in enumerate(_array(value["segments"], f"{path}.segments",
                                                          item_id, minimum=2)))
    if kind == "rounded_waypoints":
        if value["closed"] and len(value["vertices"]) < 3:
            _fail("invalid_range", f"{path}.vertices", "Closed sequences require three vertices.", item_id)
        if not value["closed"] and value["laps"] != 1:
            _fail("invalid_range", f"{path}.laps", "Open sequences require exactly one lap.", item_id)
    return Item(item_id, kind, parameters, children)


def load_mission(path: str | Path) -> Mission:
    """Load and structurally validate a V1 mission without resolving its frame."""
    data = _read(path)
    version = _version(data, "schema_version")
    _keys(data, "$", ("schema_version", "id", "frame", "items"))
    mission_id = _text(data["id"], "$.id")
    frame = data["frame"]
    _keys(frame, "$.frame", ("registration", "altitude"))
    reference = Frame(_text(frame["registration"], "$.frame.registration"),
                      _choice(frame["altitude"], "$.frame.altitude", ("world_up", "home_relative_up")))
    seen = {}
    items = tuple(_item(value, f"$.items[{i}]", seen)
                  for i, value in enumerate(_array(data["items"], "$.items")))
    return Mission(version, mission_id, reference, items)


def load_profile(path: str | Path) -> ExecutionProfile:
    """Load and structurally validate a V1 execution profile."""
    data = _read(path)
    version = _version(data, "profile_version")
    _keys(data, "$", ("profile_version", "id", "platform", "guidance", "heading", "speed",
                      "navigation_source", "entry", "terminal", "cancel"))
    profile_id = _text(data["id"], "$.id")
    platform = _choice(data["platform"], "$.platform", tuple(_GUIDANCE))
    guidance = _choice(data["guidance"], "$.guidance",
                       tuple(kind for kinds in _GUIDANCE.values() for kind in kinds))

    heading = data["heading"]
    _keys(heading, "$.heading", ("type",), ("heading_deg",))
    heading_type = _choice(heading["type"], "$.heading.type",
                           (*_HEADING["multirotor"], *_DEFERRED_HEADINGS))
    keys = ("type", "heading_deg") if heading_type == "fixed" else ("type",)
    _keys(heading, "$.heading", keys)
    degrees = _number(heading["heading_deg"], "$.heading.heading_deg") if heading_type == "fixed" else None

    speed = data["speed"]
    _keys(speed, "$.speed", ("kind", "target_mps"), ("max_mps",))
    speed_kind = _choice(speed["kind"], "$.speed.kind", tuple(_SPEED.values()))
    target = _positive(speed["target_mps"], "$.speed.target_mps")
    maximum = _positive(speed["max_mps"], "$.speed.max_mps") if "max_mps" in speed else None

    return ExecutionProfile(
        version, profile_id, platform, guidance, Heading(heading_type, degrees),
        Speed(speed_kind, target, maximum),
        _choice(data["navigation_source"], "$.navigation_source",
                ("simulator", "slam_odometry", "slam_legacy")),
        _choice(data["entry"], "$.entry", ("first_tangent", "acquire_first_waypoint")),
        _choice(data["terminal"], "$.terminal", ("end_simulation", "hold")),
        _choice(data["cancel"], "$.cancel", ("end_simulation", "brake_to_hold")),
    )


def validate_semantics(
    mission: Mission, profile: ExecutionProfile, capabilities: Capabilities,
) -> tuple[Diagnostic, ...]:
    """Check an explicitly selected executor without changing either input."""
    diagnostics = []
    platform = profile.platform
    matching_executor = capabilities.platform == platform
    fixed_wing = platform == "fixed_wing"

    if not matching_executor:
        diagnostics.append(Diagnostic(
            "platform_mismatch", "$.platform",
            f"Profile selects {platform}; executor declares {capabilities.platform}.",
            required_capability=f"platform:{platform}",
        ))

    def check(path, category, value, platform_allowed, item_id=None):
        requirement = f"{category}:{value}"
        if not platform_allowed:
            diagnostics.append(Diagnostic(
                "unsupported_capability", path, f"{platform} cannot use {requirement}.",
                item_id, requirement,
            ))
        elif matching_executor and value not in getattr(capabilities, category):
            diagnostics.append(Diagnostic(
                "unsupported_capability", path, f"Selected executor does not declare {requirement}.",
                item_id, requirement,
            ))

    check("$.guidance", "guidance", profile.guidance, profile.guidance in _GUIDANCE[platform])
    if profile.heading.type in _DEFERRED_HEADINGS:
        diagnostics.append(Diagnostic(
            "deferred_heading", "$.heading.type",
            f"Heading policy {profile.heading.type!r} is reserved for a later contract.",
            required_capability=f"heading:{profile.heading.type}",
        ))
    else:
        check("$.heading.type", "heading", profile.heading.type, profile.heading.type in _HEADING[platform])
    check("$.speed.kind", "speed", profile.speed.kind, profile.speed.kind == _SPEED[platform])
    if profile.speed.max_mps is not None and profile.speed.target_mps > profile.speed.max_mps:
        diagnostics.append(Diagnostic("speed_exceeds_maximum", "$.speed.target_mps",
                                      "Target speed exceeds the declared maximum."))
    check("$.navigation_source", "navigation_source", profile.navigation_source, True)
    check("$.entry", "entry", profile.entry, not fixed_wing or profile.entry == "first_tangent")
    check("$.terminal", "terminal", profile.terminal, not fixed_wing or profile.terminal == "end_simulation")
    check("$.cancel", "cancel", profile.cancel, not fixed_wing or profile.cancel == "end_simulation")

    def check_item(item, path):
        if item.type in _DEFERRED_ITEMS and not (
            matching_executor and platform == "multirotor"
            and item.type in _VERTICAL_ACTIONS and item.type in capabilities.items
        ):
            diagnostics.append(Diagnostic(
                "deferred_item", f"{path}.type",
                f"{item.type!r} is reserved; choose a supported mission item for V1.",
                item.id, f"items:{item.type}",
            ))
            return
        kind = item.type
        if kind == "waypoint":
            kind = f"waypoint.{item.parameter('arrival')}"
        stationary = kind in ("waypoint.stop", "hover")
        check(path, "items", kind, not fixed_wing or not stationary, item.id)
        for index, segment in enumerate(item.segments):
            check_item(segment, f"{path}.segments[{index}]")

    for index, item in enumerate(mission.items):
        check_item(item, f"$.items[{index}]")
    return tuple(diagnostics)
