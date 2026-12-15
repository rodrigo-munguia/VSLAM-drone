"""Strict V1 resource and JSON loaders for the standalone payload model."""

from dataclasses import dataclass
from hashlib import sha256
from importlib.resources import files
import json
from pathlib import Path
import re

from .slam_payload import APPROXIMATE, FIXED, FOLLOW, RIGID, MountConfig, PayloadConfig, Pose, SensorAssemblyConfig

_NAME = re.compile(r"[a-z][a-z0-9-]*")


def _unique(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f"duplicate configuration field: {key}")
        obj[key] = value
    return obj


def _keys(obj, required, optional=()):
    if not isinstance(obj, dict) or not set(required) <= obj.keys() <= set(required).union(optional):
        raise ValueError(f"expected fields {', '.join(required)}; optional {', '.join(optional)}")
    if any(value is None for value in obj.values()):
        raise ValueError("configuration fields must not be null")


def _load(value, category, relative_to=None):
    if isinstance(value, str) and _NAME.fullmatch(value):
        path = files(__package__).joinpath("payload_resources", category, f"{value}.json")
    else:
        path = Path(value)
        if relative_to is not None and not path.is_absolute():
            path = relative_to / path
        path = path.resolve()
    try:
        data = path.read_bytes()
    except OSError as error:
        raise ValueError(f"cannot read {category} configuration {value!s}") from error
    return _decode(data), Source(str(path), data), path


@dataclass(frozen=True)
class Source:
    path: str
    data: bytes

    def metadata(self):
        return {"path": self.path, "sha256": sha256(self.data).hexdigest()}


def _decode(data):
    obj = json.loads(data, object_pairs_hook=_unique)
    if (not isinstance(obj, dict) or type(obj.get("version")) is not int or obj["version"] != 1
            or not isinstance(obj.get("id"), str) or not _NAME.fullmatch(obj["id"])):
        raise ValueError("expected version 1 and a lower-case hyphenated configuration id")
    return obj


def _pose(obj):
    _keys(obj, ("position_m", "quaternion_xyzw"))
    return Pose(**obj)


def _assembly(obj):
    _keys(obj, ("version", "id", "reference", "laser_axis", "compatibility", "camera", "ahrs", "laser"))
    if obj["reference"] != "payload_ahrs_flu" or obj["laser_axis"] != "+x":
        raise ValueError("unsupported assembly reference or laser beam convention")
    config = SensorAssemblyConfig(obj["id"], *(_pose(obj[key]) for key in ("camera", "ahrs", "laser")))
    if obj["compatibility"] == "estimator_aligned":
        if not config.range_initializer_compatible:
            raise ValueError("estimator-aligned laser must share the camera center and optical axis")
    elif obj["compatibility"] != "geometry_only":
        raise ValueError("unsupported sensor compatibility declaration")
    return config


def load_sensor_assembly(value):
    """Load a named assembly or an explicit JSON path."""
    return _assembly(_load(value, "assemblies")[0])


def _payload(obj, resolve_assembly):
    _keys(obj, ("version", "id", "sensor_assembly", "mount"))
    if not isinstance(obj["sensor_assembly"], str) or not obj["sensor_assembly"]:
        raise ValueError("sensor_assembly requires a name or JSON path")
    mount = obj["mount"]
    if not isinstance(mount, dict):
        raise ValueError("mount requires an object")
    required = ["mode", "pivot", "payload_offset_m"]
    optional = []
    if mount.get("mode") != RIGID:
        required += ["heading_policy"]
        if mount.get("heading_policy") == FIXED:
            required += ["world_heading_rad"]
        elif mount.get("heading_policy") == FOLLOW:
            optional += ["initial_heading_fallback_rad"]
    if mount.get("mode") == APPROXIMATE:
        required += ["response_time_s", "max_relative_rate_rad_s", "max_relative_travel_rad"]
    _keys(mount, required, optional)
    assembly = resolve_assembly(obj["sensor_assembly"])
    return PayloadConfig(obj["id"], assembly, MountConfig(**{**mount, "pivot": _pose(mount["pivot"])}))


def resolve_payload(value):
    """Resolve a mount and assembly once, returning the exact authored bytes."""
    obj, mount_source, path = _load(value, "mounts")
    anchor = path.parent if isinstance(path, Path) else None
    assembly_source = None

    def read_assembly(reference):
        nonlocal assembly_source
        data, assembly_source, _ = _load(reference, "assemblies", anchor)
        return _assembly(data)

    config = _payload(obj, read_assembly)
    return config, mount_source, assembly_source


def load_payload(value):
    """Load a named mount or JSON path and resolve its assembly reference."""
    return resolve_payload(value)[0]


def parse_staged_payload(mount_data, assembly_data):
    """Parse a staged source pair without reopening an authored assembly path."""
    assembly = _assembly(_decode(assembly_data))
    return _payload(_decode(mount_data), lambda _reference: assembly)
