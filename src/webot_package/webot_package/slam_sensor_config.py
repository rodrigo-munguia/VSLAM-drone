"""Fixed-wing native sensor acquisition and software MEMS profile resolution."""


from .imu_errors import Channel
from .slam_payload import finite_scalar, finite_vector
from .slam_payload_config import _decode, _keys, _load

DEFAULT_IMU = "imu-mems-nominal"
STREAMS = ("camera", "ahrs", "imu", "laser")


def _seed(value):
    if type(value) is not int or not 0 <= value < 2**64:
        raise ValueError("IMU seed must be an unsigned 64-bit integer")
    return value


def parse_imu(obj):
    _keys(obj, ("version", "id", "seed", "gyro", "accel"))
    _seed(obj["seed"])
    channels = {}
    for name, unit in (("gyro", "rad_s"), ("accel", "mps2")):
        keys = (f"initial_mean_{unit}", f"initial_sigma_{unit}",
                f"white_density_{unit}_per_sqrt_hz", f"random_walk_{unit}_per_sqrt_s")
        _keys(obj[name], keys)
        vectors = [finite_vector(obj[name][key], 3, key) for key in keys]
        if any(value < 0 for vector in vectors[1:] for value in vector):
            raise ValueError("IMU noise, initial sigma and random walk must be nonnegative")
        channels[name] = Channel(*vectors)
    return channels


NAVIGATION_REFERENCES = ("payload_ahrs", "aircraft_body")


def parse_navigation(obj, step_ms):
    """Validate the optional common navigation measurement block."""
    _keys(obj, ("enabled", "sampling_period_ms", "seed", "sigma_xy_m", "sigma_z_m"),
          optional=("reference", "frame_id"))
    period = obj["sampling_period_ms"]
    if type(obj["enabled"]) is not bool or type(period) is not int or period <= 0 or period % step_ms:
        raise ValueError(f"navigation requires a Boolean enable and positive period on the {step_ms} ms lattice")
    if type(obj["seed"]) is not int or not 0 <= obj["seed"] < 2**64:
        raise ValueError("navigation seed must be an unsigned 64-bit integer")
    for key in ("sigma_xy_m", "sigma_z_m"):
        if finite_scalar(obj[key], key) < 0:
            raise ValueError("navigation sigmas must be nonnegative")
    if obj.get("reference", "payload_ahrs") not in NAVIGATION_REFERENCES:
        raise ValueError(f"navigation reference must be one of {', '.join(NAVIGATION_REFERENCES)}")
    frame_id = obj.get("frame_id", "odom")
    if type(frame_id) is not str or not frame_id.strip():
        raise ValueError("navigation frame_id must be a non-empty string")
    return obj


def parse_sensors(obj, step_ms):
    _keys(obj, ("version", "id", *STREAMS), optional=("navigation",))
    for name in STREAMS:
        stream = obj[name]
        extra = ("width", "height", "horizontal_fov_rad", "near_m", "far_m") if name == "camera" else ()
        _keys(stream, ("enabled", "sampling_period_ms", *extra))
        period = stream["sampling_period_ms"]
        if type(stream["enabled"]) is not bool or type(period) is not int or period <= 0 or period % step_ms:
            raise ValueError(f"{name} requires a Boolean enable and positive period on the {step_ms} ms lattice")
        if name == "camera":
            if any(type(stream[k]) is not int or not 1 <= stream[k] <= 4096 for k in ("width", "height")):
                raise ValueError("invalid camera resolution")
            values = [finite_scalar(stream[k], k) for k in ("horizontal_fov_rad", "near_m", "far_m")]
            if not (0 < values[0] < 3.141592653589793 and 0 < values[1] < values[2]):
                raise ValueError("invalid camera FOV or clipping planes")
    if "navigation" in obj:
        parse_navigation(obj["navigation"], step_ms)
    if not any(obj[name]["enabled"] for name in STREAMS):
        raise ValueError("sensor profile must enable at least one stream")
    return obj


def resolve_sensors(selection, imu_selection=None, seed=None, *, step_ms=8, render=True):
    data, source, _ = _load(selection, "sensors")
    sensors = parse_sensors(data, step_ms)
    if sensors["camera"]["enabled"] and not render:
        raise ValueError("camera acquisition requires rendering")
    identities = {}
    if sensors["camera"]["enabled"]:
        identities["camera"] = {"id": "webots-monocular-perspective-v1", "native_noise": 0}
    if sensors["laser"]["enabled"]:
        identities["laser"] = {"id": "webots-tfa300l-geometric-v1", "min_m": .1,
                               "upper_limit_m": 150.0, "native_noise": 0, "spot_radius_m": 0}
    result = {"configuration": sensors, "sensor_source": source.metadata(), "device_models": identities}
    sources = {"sensors": source}
    if sensors["imu"]["enabled"]:
        profile, profile_source, _ = _load(imu_selection if imu_selection is not None else DEFAULT_IMU, "imu")
        parse_imu(profile)
        sources["imu_profile"] = profile_source
        result["imu"] = {"id": profile["id"], "profile": profile, "source": profile_source.metadata(),
                         "selection": "default" if imu_selection is None else "explicit",
                         "seed": profile["seed"] if seed is None else _seed(seed),
                         "ideal_sources": {"gyro": "kinematic_ideal", "accel": "kinematic_ideal"}}
    elif imu_selection is not None or seed is not None:
        raise ValueError("IMU profile and seed require enabled raw IMU")
    return result, sources


def parse_staged_sensors(directory, metadata, step_ms):
    from hashlib import sha256

    sensors_data = (directory / "sensors.json").read_bytes()
    if sha256(sensors_data).hexdigest() != metadata["sensor_source"]["sha256"]:
        raise ValueError("staged sensor configuration hash mismatch")
    sensors = parse_sensors(_decode(sensors_data), step_ms)
    imu = None
    if sensors["imu"]["enabled"]:
        imu_data = (directory / "imu_profile.json").read_bytes()
        if sha256(imu_data).hexdigest() != metadata["imu"]["source"]["sha256"]:
            raise ValueError("staged IMU configuration hash mismatch")
        imu = parse_imu(_decode(imu_data))
    return sensors, imu
