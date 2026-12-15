"""Opt-in, causal payload attachment at the physical Mavic step boundary."""

from dataclasses import asdict, replace
from hashlib import sha256
import json
from math import isfinite
from pathlib import Path

from . import slam_payload as model
from .mission_result_adapters import quaternion
from .slam_payload_config import _decode, _keys, _load, parse_staged_payload, resolve_payload
from .slam_payload_webots import WebotsPayload, payload_scene
from .slam_sensor_config import parse_staged_sensors, resolve_sensors
from .slam_sensors_webots import SensorRecorder, device_scene

DT = .008
def mounted(config, attachment):
    _keys(attachment, ("version", "id", "pivot", "payload_offset_m"))
    return replace(config, mount=replace(config.mount, pivot=model.Pose(**attachment["pivot"]),
                                         payload_offset_m=attachment["payload_offset_m"]))


def stage_payload(args, directory):
    config, mount, assembly = resolve_payload(args.payload)
    geometry, attachment, _ = _load("mc-mavic", "attachments")
    config = mounted(config, geometry)
    log = args.log.resolve()
    trace = log.with_name(log.name + ".payload.jsonl")
    sources = {"payload": mount, "payload_assembly": assembly, "payload_attachment": attachment}
    data = {"payload": {"configuration": asdict(config), "mount_source": mount.metadata(),
                        "assembly_source": assembly.metadata(), "attachment_source": attachment.metadata(), "timing": "held_previous_body_pose",
                        "trace": str(trace), "ros": "deferred_a5b",
                        "range_initializer_geometry_compatible": config.assembly.range_initializer_compatible}}
    devices = {}
    outputs = [trace]
    if args.sensors is not None:
        sensors, sensor_sources = resolve_sensors(args.sensors, args.imu_profile, args.imu_seed, render=args.render)
        sources.update(sensor_sources)
        settings = sensors["configuration"]
        if settings["camera"]["enabled"]:
            images = log.with_name(log.name + ".sensors")
            sensors["image_directory"] = str(images)
            outputs.append(images)
        sensors.update(gravity_mps2=9.81, simulation_step_ms=8,
                       effective_sampling_period_ms={key: item["sampling_period_ms"] for key,item in settings.items()
                           if isinstance(item,dict) and item["enabled"]})
        devices = device_scene(settings, probe_native_imu=True)
        data["sensors"] = sensors
    protected = {Path(s.path).resolve() for s in sources.values()}
    if log in protected or any(p.exists() or p.is_symlink() or p.resolve() in protected for p in outputs):
        raise ValueError("payload outputs must be new and cannot replace configuration inputs")
    for name, source in sources.items():
        (directory/f"{name}.json").write_bytes(source.data)
    initial = model.initialize(config, model.AircraftPose(0, model.Pose()))
    return data, payload_scene(config, devices, exposed_rotation=False,
                               initial_rotation=initial.snapshot.relative_quaternion_xyzw)


def committed_state(command, aircraft):
    """Compose held Q with measured B without advancing response state."""
    snap = command.snapshot
    pivot = aircraft.pose.compose(command.config.mount.pivot)
    q = snap.relative_quaternion_xyzw
    payload = pivot.compose(model.Pose(model.rotate(q, command.config.mount.payload_offset_m), q))
    assembly = command.config.assembly
    laser = payload.compose(assembly.laser)
    target, _, _ = model._target(command.config.mount, aircraft, pivot, command.heading_rad)
    return replace(command, snapshot=replace(
        snap, aircraft=aircraft, pivot=pivot, payload=payload, camera=payload.compose(assembly.camera),
        ahrs=payload.compose(assembly.ahrs), laser=laser,
        beam_direction_enu=model.rotate(laser.quaternion_xyzw, model.FORWARD),
        desired_quaternion_xyzw=target,
        target_error_rad=model.rotation_distance(payload.quaternion_xyzw, target)))


def run_attached(robot, driver, directory, spec):
    geometry = (directory/"payload_attachment.json").read_bytes()
    if sha256(geometry).hexdigest() != spec["payload"]["attachment_source"]["sha256"]:
        raise ValueError("staged attachment hash mismatch")
    config = mounted(parse_staged_payload((directory/"payload.json").read_bytes(),
                                         (directory/"payload_assembly.json").read_bytes()), _decode(geometry))
    body = robot.getSelf()
    attachment = WebotsPayload(robot, slot=True)
    recorder = None
    probes = {}
    if metadata := spec.get("sensors"):
        settings, channels = parse_staged_sensors(directory, metadata, 8)
        recorder = SensorRecorder(robot, settings, metadata, channels, 8, metadata["gravity_mps2"])
        if settings["imu"]["enabled"]:
            for name in ("gyro", "accel"):
                device = robot.getDevice("slam_"+name)
                device.enable(8)
                probes[name] = device
    aircraft_imu = robot.getDevice("inertial unit")

    def body_pose():
        return model.AircraftPose(robot.getTime(), model.Pose(body.getPosition(), quaternion(body.getOrientation())))

    aircraft = body_pose()
    state = model.initialize(config, aircraft)
    command = state
    # Spawn is authored level. The queued initialization takes effect at the first step.
    attachment.queue(command)
    with Path(spec["payload"]["trace"]).open("x") as stream:
        def record(actual, input_tick):
            tick = round(actual.time_s/DT)
            row = {"tick": tick, "webots_time_s": actual.time_s,
                   "webots_position": actual.pose.position_m, "webots_orientation": body.getOrientation(),
                   "input_body_tick": input_tick, "aircraft_velocity": body.getVelocity()}
            row["payload"] = attachment.read(committed_state(command, actual), row)
            if tick:
                row["flight_ahrs_xyzw"] = aircraft_imu.getQuaternion()
                if probes:
                    row["native_imu_probe"] = {key: [x if isfinite(x) else None for x in dev.getValues()]
                                               for key,dev in probes.items()}
            if recorder:
                recorder.read(row)
                if tick == 0 and recorder.errors:
                    row["imu_initial_bias"] = recorder.errors.initial_bias
            stream.write(json.dumps(row, separators=(",",":"), allow_nan=False)+"\n")

        record(aircraft, None)
        while robot.step(8) != -1:
            used_tick = round(aircraft.time_s/DT)
            aircraft = body_pose()
            record(aircraft, used_tick)
            driver.step()
            if (directory / "result").exists():
                break
            # First interval uses the initialized command. Subsequent commands
            # use the latest committed attitude and advance one simulation step.
            state = model.step(state, model.AircraftPose(aircraft.time_s, aircraft.pose))
            command = state
            attachment.queue(command)
