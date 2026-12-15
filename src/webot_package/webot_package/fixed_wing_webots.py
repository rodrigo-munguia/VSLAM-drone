"""Source-tree Webots launcher for fixed-wing fixtures and opt-in V1 missions."""

import argparse
from dataclasses import asdict, replace
from hashlib import sha256
from itertools import repeat
import json
from math import atan2, cos, dist, hypot, isclose, radians, sin, sqrt
import os
from pathlib import Path
import re
import signal
import subprocess
from tempfile import TemporaryDirectory
import traceback

from .environmental_wind import CALM, disturbance_path
from .environmental_disturbance import LATTICE_S, LATTICE_VERSION, parse_environment
from .fixed_wing_disturbance import DEFAULT_RESPONSE, ResponseState, parse_response, response_path
from .fixed_wing_model import Command, Config, observe, observe_disturbed, step, step_disturbed, trim_state
from .fixed_wing_guidance import initialize, update
from .fixed_wing_mission import decision_record, load_run
from . import slam_payload
from .slam_payload_config import parse_staged_payload, resolve_payload
from .slam_payload_webots import WebotsPayload, aircraft_sample, axis_angle, payload_scene
from .slam_sensor_config import parse_staged_sensors, resolve_sensors
from .slam_sensors_webots import SensorRecorder, device_scene


PROJECT = Path(__file__).resolve().parents[1]
FIXTURES = PROJECT / "resource" / "fixed_wing_a2a.json"
CONTROLLER = "fixed_wing_controller"
PROTO = "FixedWingKinematic.proto"
POSE_LIMIT = 1e-5
TIME_LIMIT = 1e-8
VIEW_OFFSET = (-8.0, -13.0, 6.5)


def _axis_angle(matrix):
    """Convert an active row-major rotation to a Webots SFRotation."""
    a, b, c = matrix
    trace = a[0] + b[1] + c[2]
    # Use the largest quaternion term as the divisor near 180 degrees.
    if trace > 0:
        scale = 2 * sqrt(1 + trace)
        w, x, y, z = scale / 4, (c[1] - b[2]) / scale, (a[2] - c[0]) / scale, (b[0] - a[1]) / scale
    elif a[0] >= max(b[1], c[2]):
        scale = 2 * sqrt(1 + a[0] - b[1] - c[2])
        w, x, y, z = (c[1] - b[2]) / scale, scale / 4, (a[1] + b[0]) / scale, (a[2] + c[0]) / scale
    elif b[1] >= c[2]:
        scale = 2 * sqrt(1 - a[0] + b[1] - c[2])
        w, x, y, z = (a[2] - c[0]) / scale, (a[1] + b[0]) / scale, scale / 4, (b[2] + c[1]) / scale
    else:
        scale = 2 * sqrt(1 - a[0] - b[1] + c[2])
        w, x, y, z = (b[0] - a[1]) / scale, (a[2] + c[0]) / scale, (b[2] + c[1]) / scale, scale / 4
    if w < 0:
        w, x, y, z = -w, -x, -y, -z
    vector_length = hypot(x, y, z)
    if vector_length == 0:
        return (0.0, 0.0, 1.0, 0.0)
    return (x / vector_length, y / vector_length, z / vector_length, 2 * atan2(vector_length, w))


def _orientation_error(expected, actual):
    actual_rows = (actual[0:3], actual[3:6], actual[6:9])
    a, b, c = (
        tuple(sum(x * y for x, y in zip(left, right)) for right in actual_rows)
        for left in expected
    )
    sine = hypot(c[1] - b[2], a[2] - c[0], b[0] - a[1]) / 2
    cosine = (a[0] + b[1] + c[2] - 1) / 2
    return atan2(sine, cosine)


def _ticks(seconds, interval, label="fixture times"):
    count = round(seconds / interval)
    if count <= 0 or not isclose(seconds, count * interval, rel_tol=0, abs_tol=1e-9):
        raise ValueError(f"{label} must be positive integer multiples of the model step")
    return count


def _load_fixture(path, name):
    data = json.loads(path.read_text())
    config = Config(**data["model"])
    fixture = data["fixtures"][name]
    spawn = fixture["spawn"]
    state = trim_state(
        config,
        position=spawn["position"],
        airspeed=spawn.get("airspeed", 15.0),
        air_course=radians(spawn.get("air_course_deg", 0.0)),
        flight_path_angle=radians(spawn.get("flight_path_deg", 0.0)),
        bank=radians(spawn.get("bank_deg", 0.0)),
    )
    segments = tuple(
        (
            _ticks(segment["seconds"], config.step_s),
            Command(
                airspeed=segment.get("airspeed", 15.0),
                bank=radians(segment.get("bank_deg", 0.0)),
                flight_path_angle=radians(segment.get("flight_path_deg", 0.0)),
            ),
        )
        for segment in fixture["segments"]
    )
    if not segments:
        raise ValueError("fixture must have at least one command segment")
    capture = {_ticks(seconds, config.step_s) for seconds in fixture.get("image_seconds", [])}
    if capture and max(capture) >= sum(count for count, _ in segments):
        raise ValueError("image times must precede the final simulation tick")
    return config, state, segments, capture


def _numbers(values):
    return " ".join(format(value, ".17g") for value in values)


def _viewpoint(position):
    # A fixed world-space look direction with a translated viewpoint.
    # R2025a Viewpoint faces along local +X, with +Z up.
    length = hypot(*VIEW_OFFSET)
    back = tuple(value / length for value in VIEW_OFFSET)
    horizontal = hypot(*back[:2])
    right = (-back[1] / horizontal, back[0] / horizontal, 0.0)
    up = (-back[2] * right[1], back[2] * right[0], horizontal)
    forward = tuple(-value for value in back)
    left = tuple(-value for value in right)
    orientation = _axis_angle(tuple(zip(forward, left, up)))
    return (
        f"DEF FW_VIEWPOINT Viewpoint {{\n  orientation {_numbers(orientation)}\n"
        f"  position {_numbers(_view_position(position))}\n  near 0.2\n}}"
    )


def _view_position(position):
    return [coordinate + offset for coordinate, offset in zip(position, VIEW_OFFSET)]


def _stage_world(project, environment, config, snapshot, payload=None, sensors=None):
    text = environment.read_text()
    if not re.search(r'^\s*coordinateSystem\s+"ENU"\s*$', text, re.MULTILINE):
        raise ValueError("fixed-wing execution requires an explicitly ENU environment")
    timestep = re.search(r"^\s*basicTimeStep\s+(\d+)\s*$", text, re.MULTILINE)
    if timestep is None or int(timestep[1]) / 1000 != config.step_s:
        raise ValueError("environment basicTimeStep must equal the model step")
    # Accept the Earth-world layout only: a single final, top-level Mavic.
    # Refuse unfamiliar structure instead of silently removing other nodes.
    aircraft = re.search(r"^Mavic2Pro[ \t]*\{.*?^}", text, re.MULTILINE | re.DOTALL)
    if aircraft is None or text[aircraft.end():].strip():
        raise ValueError("environment must end with a single top-level Mavic2Pro block")
    terrain = text[:aircraft.start()]
    terrain, externs = re.subn(r'^EXTERNPROTO "[^"\n]*/Mavic2Pro\.proto"$',
                              'EXTERNPROTO "../protos/FixedWingKinematic.proto"',
                              terrain, flags=re.MULTILINE)
    terrain, viewpoints = re.subn(r"^Viewpoint\s*\{.*?^}", _viewpoint(snapshot.state.position),
                                  terrain, flags=re.MULTILINE | re.DOTALL)
    if externs != 1 or viewpoints != 1:
        raise ValueError("expected one Mavic EXTERNPROTO and one Viewpoint")
    terrain += (
        "FixedWingKinematic {\n"
        f"  translation {_numbers(snapshot.state.position)}\n"
        f"  rotation {_numbers(_axis_angle(snapshot.orientation))}\n"
        "}\n"
    )

    worlds = project / "worlds"
    worlds.mkdir()
    # Preserve the base world's relative assets in the temporary project.
    for asset in environment.parent.iterdir():
        if not asset.name.startswith(".") and asset.suffix != ".wbt":
            (worlds / asset.name).symlink_to(asset, target_is_directory=asset.is_dir())
    (project / "protos").mkdir()
    proto = project / "protos" / PROTO
    original = PROJECT / "protos" / PROTO
    if payload is None:
        proto.symlink_to(original)
    else:
        scene = original.read_text()
        scene, interface_count = re.subn(r"(PROTO FixedWingKinematic \[)", r"\1\n  field SFRotation slamMountRotation 0 0 1 0",
                                         scene, count=1)
        scene, mount_count = re.subn(r"DEF PAYLOAD_MOUNT Pose \{[^{}]*\}",
                                     lambda _: payload_scene(payload.config, device_scene(sensors) if sensors is not None else None), scene)
        if interface_count != 1 or mount_count != 1:
            raise ValueError("expected one aircraft PROTO interface and payload attachment marker")
        proto.write_text(scene)
        position = terrain.rfind("\n}")
        terrain = (terrain[:position] + "\n  slamMountRotation "
                   + _numbers(axis_angle(payload.snapshot.relative_quaternion_xyzw)) + terrain[position:])
    (project / "controllers").mkdir()
    (project / "controllers" / CONTROLLER).symlink_to(
        PROJECT / "controllers" / CONTROLLER, target_is_directory=True
    )
    world = worlds / "fixed_wing.wbt"
    world.write_text(terrain)
    return world


def _pose_row(supervisor, node, translation, rotation, snapshot, command, tick):
    read_position = node.getPosition()
    read_rotation = node.getOrientation()
    applied_position = translation.getSFVec3f()
    position_error = dist(snapshot.state.position, read_position)
    field_error = dist(snapshot.state.position, applied_position)
    orientation_error = _orientation_error(snapshot.orientation, read_rotation)
    webots_time = supervisor.getTime()
    return {
        "tick": tick, "webots_time_s": webots_time, "model": asdict(snapshot),
        "command": asdict(command) if command is not None else None,
        "applied_position": applied_position,
        "applied_axis_angle": rotation.getSFRotation(), "webots_position": read_position,
        "webots_orientation": read_rotation, "position_error_m": position_error,
        "field_error_m": field_error, "orientation_error_rad": orientation_error,
        "time_error_s": abs(webots_time - snapshot.state.time_s),
    }


def _write_record(log, row):
    log.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")


def _check_pose(row, interval):
    if (max(row["position_error_m"], row["field_error_m"], row["orientation_error_rad"]) > POSE_LIMIT
            or max(row["time_error_s"], abs(row["webots_time_s"] - row["tick"] * interval)) > TIME_LIMIT):
        raise RuntimeError(f"pose/time parity failed at tick {row['tick']}: {row}")


def _record(supervisor, node, translation, rotation, snapshot, command, tick, interval, log):
    row = _pose_row(supervisor, node, translation, rotation, snapshot, command, tick)
    _write_record(log, row)
    _check_pose(row, interval)


def _apply_step(supervisor, translation, rotation, view, snapshot, step_ms):
    translation.setSFVec3f(list(snapshot.state.position))
    rotation.setSFRotation(list(_axis_angle(snapshot.orientation)))
    if view is not None:
        view.setSFVec3f(_view_position(snapshot.state.position))
    return supervisor.step(int(step_ms)) != -1


MISSION_EXIT = {"complete": 0, "failed": 1, "cancelled": 130}


def _terminal(status, cause, tick, state=None):
    return {
        "record": "mission_terminal", "status": status, "cause": cause,
        "last_valid_tick": tick, "last_valid_state": asdict(state) if state else None,
    }


def _wind_telemetry(snapshot, wind):
    if not wind.speed:
        return {}
    state = snapshot.state
    horizontal = state.airspeed * cos(state.flight_path_angle)
    return {"wind": {
        "wind_enu_mps": wind.enu_mps,
        "air_velocity_enu_mps": (horizontal*cos(state.air_course), horizontal*sin(state.air_course),
                                 state.airspeed*sin(state.flight_path_angle)),
        "ground_horizontal_speed_mps": hypot(*snapshot.ground_velocity[:2]),
        "crab_rad": atan2(sin(state.air_course-snapshot.ground_course),
                          cos(state.air_course-snapshot.ground_course)),
    }}


def _execute_mission(supervisor, run, log, cancel, capture, images, render, *,
                     timeline=None, response_config=None, initial_diagnostic=None, payload_config=None, sensor_config=None):
    """Apply each command once and score guidance only after pose verification."""
    tick, committed = None, None
    try:
        step_ms = supervisor.getBasicTimeStep()
        aircraft = run.plan.aircraft
        wind = run.plan.wind
        wind_options = {"wind": wind} if wind.speed else {}
        if step_ms / 1000 != aircraft.step_s:
            raise RuntimeError(f"model step differs from Webots basicTimeStep {step_ms} ms")
        node = supervisor.getSelf()
        translation, rotation = node.getField("translation"), node.getField("rotation")
        view = supervisor.getFromDef("FW_VIEWPOINT").getField("position") if render else None
        decision = run.initial
        response = ResponseState()
        maximum = run.plan.profile.speed.max_mps
        disturbed = initial_diagnostic
        snapshot = decision.tracking.snapshot
        row = _pose_row(supervisor, node, translation, rotation, snapshot, None, 0)
        _check_pose(row, aircraft.step_s)
        attachment = WebotsPayload(node) if payload_config is not None else None
        recorder = None
        if sensor_config is not None:
            settings, metadata, channels = sensor_config
            recorder = SensorRecorder(supervisor, settings, metadata, channels, step_ms, metadata["gravity_mps2"])
        if attachment is not None:
            payload = slam_payload.initialize(payload_config, aircraft_sample(snapshot))
            row["payload"] = attachment.read(payload, row)
        if recorder:
            recorder.read(row)
            if recorder.errors:
                row["imu_initial_bias"] = recorder.errors.initial_bias
        tick, committed = 0, snapshot.state
        _write_record(log, dict(row, record="mission_tick", guidance=decision_record(decision),
                                **({"wind": disturbed} if timeline else _wind_telemetry(snapshot, wind))))
        log.flush()
        while decision.command is not None:
            if cancel.exists():
                return _terminal("cancelled", "operator cancellation", tick, committed)
            if tick >= run.max_ticks:
                return _terminal("failed", "mission progress watchdog elapsed", tick, committed)
            command = decision.command
            if timeline:
                candidate, next_response, next_diagnostic = step_disturbed(
                    aircraft, committed, command, timeline, response_config, response, maximum)
            else:
                candidate = step(aircraft, committed, command, **wind_options)
            if attachment is not None:
                next_payload = slam_payload.step(payload, aircraft_sample(candidate))
                attachment.queue(next_payload)
            if not _apply_step(supervisor, translation, rotation, view, candidate, step_ms):
                if cancel.exists():
                    return _terminal("cancelled", "operator cancellation", tick, committed)
                raise RuntimeError("Webots stopped before the requested boundary")
            row = _pose_row(supervisor, node, translation, rotation, candidate, command, tick + 1)
            _check_pose(row, aircraft.step_s)
            if attachment is not None:
                row["payload"] = attachment.read(next_payload, row)
                payload = next_payload
            tick, committed = tick + 1, candidate.state
            if timeline:
                response, disturbed = next_response, next_diagnostic
            atmosphere = {"wind": disturbed} if timeline else _wind_telemetry(candidate, wind)
            try:
                if recorder:
                    recorder.read(row)
                decision = update(run.plan, candidate, decision.progress)
            except Exception:
                _write_record(log, dict(row, record="mission_tick", guidance=None, **atmosphere))
                raise
            _write_record(log, dict(row, record="mission_tick", guidance=decision_record(decision),
                                    **atmosphere))
            if images and tick in capture:
                supervisor.exportImage(str(images / f"mission-{tick:06d}.jpg"), 92)
        status = decision.progress.status
        cause = (f"{decision.diagnostic.code}: {decision.diagnostic.message}"
                 if decision.diagnostic else "directed final gate")
        return _terminal(status, cause, tick, committed)
    except Exception as error:
        return _terminal("failed", f"{type(error).__name__}: {error}", tick, committed)


def _initialize_fluctuations(run, environment, response):
    if environment is None or not environment.fluctuates:
        return run, None, None
    timeline = environment.timeline(run.max_ticks * run.plan.aircraft.step_s)
    state = run.initial.tracking.snapshot.state
    snapshot, diagnostics = observe_disturbed(
        run.plan.aircraft,state,run.initial.progress.command,timeline,response,ResponseState(),
        run.plan.profile.speed.max_mps)
    initial = initialize(run.plan,state,snapshot=snapshot)
    if initial.command is None:
        raise ValueError(f"initial disturbance rejected: {initial.diagnostic}")
    return replace(run,initial=initial),timeline,diagnostics


def _mission_controller(supervisor, directory):
    spec = json.loads((directory / "spec.json").read_text())
    with Path(spec["log"]).open("a", encoding="utf-8") as log:
        try:
            atmosphere = (parse_environment((directory / "disturbance.json").read_bytes(),
                                            spec.get("seed_override")) if spec.get("disturbance") else None)
            response = (parse_response((directory / "response.json").read_bytes())
                        if spec.get("response") else None)
            run = load_run(directory / "mission.json", directory / "profile.json",
                           Path(spec["environment"]), Config(**spec["aircraft"]),
                           wind=atmosphere.mean if atmosphere else CALM)
            run, timeline, diagnostics = _initialize_fluctuations(run, atmosphere, response)
            images = Path(spec["images"]) if spec["images"] else None
            payload_config = (parse_staged_payload((directory / "payload.json").read_bytes(),
                                                   (directory / "payload_assembly.json").read_bytes())
                              if spec.get("payload") else None)
            sensor_config = None
            if spec.get("sensors"):
                metadata = spec["sensors"]
                settings, channels = parse_staged_sensors(directory, metadata, supervisor.getBasicTimeStep())
                sensor_config = (settings, metadata, channels)
            final = _execute_mission(supervisor, run, log, directory / "cancel",
                                     set(spec["capture"]), images, spec["render"], timeline=timeline,
                                     response_config=response, initial_diagnostic=diagnostics,
                                     payload_config=payload_config, sensor_config=sensor_config)
        except (OSError, ValueError) as error:
            final = _terminal("failed", f"controller preflight: {error}", None)
        _write_record(log, final)
    (directory / "result").write_text(final["status"])
    print(f"Fixed-wing mission {final['status']}: {final['cause']}", flush=True)
    supervisor.simulationQuit(MISSION_EXIT[final["status"]])


def run_controller():
    """Run one finite command fixture on a synchronous Webots Robot."""
    from controller import Supervisor

    supervisor = Supervisor()
    if mission_directory := os.environ.get("FW_A3B_MISSION_DIR"):
        _mission_controller(supervisor, Path(mission_directory))
        return
    try:
        name = os.environ["FW_A2A_FIXTURE"]
        config, state, segments, capture = _load_fixture(Path(os.environ["FW_A2A_CONFIG"]), name)
        step_ms = supervisor.getBasicTimeStep()
        if step_ms / 1000 != config.step_s:
            raise ValueError(f"model step differs from Webots basicTimeStep {step_ms} ms")
        node = supervisor.getSelf()
        translation = node.getField("translation")
        rotation = node.getField("rotation")
        images = os.environ.get("FW_A2A_IMAGES")
        view = None
        if os.environ["FW_A2A_RENDER"] == "1":
            view = supervisor.getFromDef("FW_VIEWPOINT").getField("position")
        first_command = segments[0][1]
        commands = (command for count, command in segments for command in repeat(command, count))
        with Path(os.environ["FW_A2A_LOG"]).open("w", encoding="utf-8") as log:
            snapshot = observe(config, state, first_command)
            _record(supervisor, node, translation, rotation, snapshot, first_command, 0, config.step_s, log)
            for tick, command in enumerate(commands, start=1):
                snapshot = step(config, snapshot.state, command)
                if not _apply_step(supervisor, translation, rotation, view, snapshot, step_ms):
                    raise RuntimeError(f"Webots stopped before tick {tick} completed")
                _record(supervisor, node, translation, rotation, snapshot, command, tick, config.step_s, log)
                if images and tick in capture:
                    supervisor.exportImage(str(Path(images) / f"{name}-{tick:04d}.jpg"), 92)
        print(f"Fixed-wing {name}: recorded ticks 0..{tick}", flush=True)
    except Exception:
        traceback.print_exc()
        supervisor.simulationQuit(1)
        raise
    supervisor.simulationQuit(0)


def _run_mission_process(command, env, directory, log_path):
    """Forward operator cancellation at a tick boundary and validate exit provenance."""
    cancelled = False

    def request_cancel(_signum, _frame):
        nonlocal cancelled
        cancelled = True
        (directory / "cancel").touch()

    prior = {sig: signal.signal(sig, request_cancel) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        with subprocess.Popen(command, env=env, start_new_session=True) as process:
            while True:
                try:
                    code = process.wait(timeout=0.2)
                    break
                except subprocess.TimeoutExpired:
                    if cancelled:
                        try:
                            code = process.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            try:
                                os.killpg(process.pid, signal.SIGTERM)
                                process.wait(timeout=2)
                            except ProcessLookupError:
                                pass
                            except subprocess.TimeoutExpired:
                                try:
                                    os.killpg(process.pid, signal.SIGKILL)
                                except ProcessLookupError:
                                    pass
                            code = process.wait()
                        break
    except OSError as error:
        with log_path.open("a", encoding="utf-8") as log:
            _write_record(log, _terminal("failed", f"Webots launch failed: {error}", None))
        print(f"Fixed-wing mission failed: {error}", flush=True)
        return MISSION_EXIT["failed"]
    finally:
        for sig, handler in prior.items():
            signal.signal(sig, handler)
    result = directory / "result"
    if result.is_file():
        status = result.read_text()
        if status in MISSION_EXIT:
            return MISSION_EXIT[status] if status != "complete" or code == 0 else 1
    status = "cancelled" if cancelled else "failed"
    cause = ("operator cancellation before controller exit record" if cancelled else
             f"Webots exited without a controller terminal record (exit {code})")
    with log_path.open("a", encoding="utf-8") as log:
        _write_record(log, _terminal(status, cause, None))
    print(f"Fixed-wing mission {status}: {cause}", flush=True)
    return MISSION_EXIT[status]


def _launch_mission(args, environment, env, directory, command, *, on_preflight=None, dry_run=False):
    """Snapshot supplied files and preflight before starting the simulator."""
    for name in ("mission", "profile"):
        (directory / f"{name}.json").write_bytes(getattr(args, name).read_bytes())
    overrides = json.loads(args.aircraft_config.read_text()) if args.aircraft_config else {}
    if not isinstance(overrides, dict) or any(type(value) not in (int, float) for value in overrides.values()):
        raise ValueError("--aircraft-config requires an object of numeric FW-A1 Config fields")
    aircraft = Config(**overrides)
    disturbance = response_record = atmosphere = response = None
    wind = CALM
    if args.disturbance:
        path = disturbance_path(args.disturbance)
        if path == args.log.resolve():
            raise ValueError("--log cannot replace the disturbance input")
        data = path.read_bytes()
        atmosphere = parse_environment(data,args.disturbance_seed)
        wind = atmosphere.mean
        (directory / "disturbance.json").write_bytes(data)
        disturbance = {"version": atmosphere.version, "id": atmosphere.id, "path": str(path),
                       "sha256": sha256(data).hexdigest(), "mean_wind_enu_mps": wind.enu_mps}
        if atmosphere.version == 2:
            disturbance.update(effective_seed=atmosphere.seed, gusts=[asdict(g) for g in atmosphere.gusts],
                               turbulence={"model": "gauss_markov", "enabled": any(atmosphere.sigma),
                                           "sigma_enu_mps": atmosphere.sigma,
                                           "correlation_time_enu_s": atmosphere.correlation_s},
                               lattice_version=LATTICE_VERSION,lattice_step_s=LATTICE_S)
    if args.disturbance_response and args.disturbance_response != "disabled" and (
            atmosphere is None or atmosphere.version != 2):
        raise ValueError("an aircraft disturbance response requires a V2 disturbance")
    if atmosphere and atmosphere.version == 2:
        selection = args.disturbance_response or (DEFAULT_RESPONSE if atmosphere.fluctuates else "disabled")
        if selection != "disabled":
            path = response_path(selection)
            if path == args.log.resolve():
                raise ValueError("--log cannot replace the response input")
            data = path.read_bytes()
            response = parse_response(data)
            (directory / "response.json").write_bytes(data)
            response_record = {"version": 1, "path": str(path), "sha256": sha256(data).hexdigest(),
                               "enabled": True, **asdict(response)}
        else:
            response_record = {"enabled": False}
    run = load_run(directory / "mission.json", directory / "profile.json", environment, aircraft, wind=wind)
    run, timeline, _ = _initialize_fluctuations(run, atmosphere, response)
    capture = sorted({_ticks(seconds, aircraft.step_s, "--capture-at times")
                      for seconds in args.capture_at})
    metadata = run.metadata()
    payload = None
    if args.payload is not None:
        configuration, mount, assembly = resolve_payload(args.payload)
        protected = {Path(source.path).resolve() for source in (mount, assembly)}
        names = [args.log]
        if args.images:
            names.extend(args.images / f"mission-{tick:06d}.jpg" for tick in capture)
        if any(path.resolve() in protected for path in names):
            raise ValueError("output cannot replace a payload configuration input")
        (directory / "payload.json").write_bytes(mount.data)
        (directory / "payload_assembly.json").write_bytes(assembly.data)
        payload = slam_payload.initialize(configuration, aircraft_sample(run.initial.tracking.snapshot))
        metadata["payload"] = {"version": 1, "mount_source": mount.metadata(),
                               "assembly_source": assembly.metadata(), "configuration": asdict(configuration),
                               "range_initializer_geometry_compatible": configuration.assembly.range_initializer_compatible}
    sensor_settings = None
    if args.sensors is not None:
        sensor_metadata, sensor_sources = resolve_sensors(args.sensors, args.imu_profile, args.imu_seed,
                                                          step_ms=round(aircraft.step_s*1000),
                                                          render=not args.no_rendering)
        image_directory = args.log.resolve().with_name(args.log.name + ".sensors")
        protected = {Path(source.path).resolve() for source in sensor_sources.values()}
        if payload is not None:
            protected.update(Path(source.path).resolve() for source in (mount, assembly))
        outputs = [args.log]
        if args.images:
            outputs.extend(args.images / f"mission-{tick:06d}.jpg" for tick in capture)
        if any(path.resolve() in protected for path in outputs):
            raise ValueError("output cannot replace a sensor configuration input")
        sensor_settings = sensor_metadata["configuration"]
        if sensor_settings["camera"]["enabled"]:
            if image_directory.exists() or image_directory.is_symlink():
                raise ValueError("camera recording directory already exists")
            sensor_metadata["image_directory"] = str(image_directory)
        match = re.search(r"^\s*gravity\s+([0-9.]+)\s*$", run.environment.read_text(), re.MULTILINE)
        if match is None:
            raise ValueError("sensor acquisition requires explicit WorldInfo gravity")
        sensor_metadata.update(gravity_mps2=float(match[1]), simulation_step_ms=round(aircraft.step_s*1000),
                               effective_sampling_period_ms={name: settings["sampling_period_ms"]
                                   for name, settings in sensor_settings.items()
                                   if isinstance(settings, dict) and settings["enabled"]})
        for name, source in sensor_sources.items():
            (directory / f"{name}.json").write_bytes(source.data)
        metadata["sensors"] = sensor_metadata
    world = _stage_world(directory, run.environment, aircraft, run.initial.tracking.snapshot, payload,
                         sensor_settings)
    if wind.speed:
        metadata.update(disturbance=disturbance, wind_information="perfect_constant",
                        minimum_nominal_ground_speed_mps=run.plan.minimum_ground_speed_mps)
    if timeline:
        metadata.update(disturbance=disturbance, disturbance_response=response_record,
                        wind_information="mean_only")
    if on_preflight is not None:
        resolved = dict(metadata, disturbance=disturbance) if disturbance else metadata
        if response_record is not None:
            resolved = dict(resolved, disturbance_response=response_record)
        on_preflight(resolved, run.plan.path)
    if dry_run:
        if on_preflight is None:
            print(json.dumps(metadata, indent=2, allow_nan=False))
        return 0
    log_path = args.log.resolve()
    log_path.parent.mkdir(parents=True, exist_ok=True)
    if args.images:
        args.images.mkdir(parents=True, exist_ok=True)
    if sensor_settings is not None and sensor_settings["camera"]["enabled"]:
        image_directory.mkdir()
    spec = {
        "log": str(log_path), "environment": str(run.environment), "aircraft": asdict(aircraft),
        "capture": capture, "images": str(args.images.resolve()) if args.images else None,
        "render": not args.no_rendering,
    }
    if disturbance:
        spec["disturbance"] = True
        if args.disturbance_seed is not None:
            spec["seed_override"] = args.disturbance_seed
    if response is not None:
        spec["response"] = True
    if payload is not None:
        spec["payload"] = True
    if sensor_settings is not None:
        spec["sensors"] = sensor_metadata
    (directory / "spec.json").write_text(json.dumps(spec))
    with log_path.open("w", encoding="utf-8") as log:
        _write_record(log, metadata)
    env["FW_A3B_MISSION_DIR"] = str(directory)
    return _run_mission_process([*command, str(world)], env, directory, log_path)


def main(argv=None, *, on_preflight=None, dry_run=False):
    """Stage a fixed-wing project without touching the multirotor world."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--environment", default="earth_aerial.wbt",
                        help="Earth world basename in worlds/ or an absolute world path")
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--fixture", help="fixture from --config (default: east)")
    selection.add_argument("--mission", type=Path, help="V1 geographical mission JSON")
    parser.add_argument("--profile", type=Path, help="V1 execution profile JSON for --mission")
    parser.add_argument("--config", type=Path, help="fixture configuration JSON")
    parser.add_argument("--disturbance", help="named ENU disturbance or V1/V2 JSON path (mission only)")
    parser.add_argument("--disturbance-seed", type=int, help="override the V2 stochastic seed")
    parser.add_argument("--disturbance-response", help="fixed-wing response name, JSON path, or disabled")
    parser.add_argument("--sensors", help="native payload sensor acquisition name or JSON")
    parser.add_argument("--imu-profile", help="raw IMU error profile name or JSON")
    parser.add_argument("--imu-seed", type=int, help="override the independent raw IMU seed")
    parser.add_argument("--payload", help="named SLAM mount or custom JSON path (mission only)")
    parser.add_argument("--dry-run", action="store_true", help="validate mission inputs without starting Webots")
    parser.add_argument("--aircraft-config", type=Path, help="FW-A1 Config field overrides (mission only)")
    parser.add_argument("--log", type=Path, required=True, help="output JSON Lines file")
    parser.add_argument("--images", type=Path, help="output directory for viewport screenshots")
    parser.add_argument("--capture-at", action="append", type=float, default=[],
                        help="mission simulation second for a viewport capture (repeatable)")
    parser.add_argument("--mode", choices=("fast", "realtime"), default="realtime")
    parser.add_argument("--no-rendering", action="store_true")
    parser.add_argument("--webots", default="webots")
    args = parser.parse_args(argv)
    dry_run = dry_run or args.dry_run
    if args.sensors is not None and (not args.mission or args.payload is None):
        parser.error("--sensors requires a mission and --payload")
    if args.sensors is None and (args.imu_profile is not None or args.imu_seed is not None):
        parser.error("IMU options require --sensors")
    if (args.disturbance_seed is not None or args.disturbance_response) and not args.disturbance:
        parser.error("seed and response options require --disturbance")
    if args.images and args.no_rendering:
        parser.error("--images requires rendering")
    if bool(args.mission) != bool(args.profile):
        parser.error("--mission and --profile must be supplied together")
    if args.mission and args.config:
        parser.error("--config is fixture-only; use --aircraft-config in mission mode")
    if not args.mission and (args.aircraft_config or args.capture_at or args.disturbance or args.payload is not None):
        parser.error("--aircraft-config, --disturbance, --payload and --capture-at require mission mode")
    if args.capture_at and not args.images:
        parser.error("--capture-at requires --images")

    environment = Path(args.environment)
    if not environment.is_absolute():
        if environment.name != args.environment:
            parser.error("use a world basename or an absolute path")
        environment = PROJECT / "worlds" / environment
    if dry_run and not args.mission:
        parser.error("preflight requires --mission and --profile")
    fixture, config_path = args.fixture or "east", args.config or FIXTURES
    env = dict(os.environ, FW_A2A_FIXTURE=fixture, FW_A2A_CONFIG=str(config_path.resolve()),
               FW_A2A_LOG=str(args.log.resolve()), PYTHONDONTWRITEBYTECODE="1",
               FW_A2A_RENDER="0" if args.no_rendering else "1")
    env.pop("FW_A2A_IMAGES", None)
    env.pop("FW_A3B_MISSION_DIR", None)
    env["PYTHONPATH"] = os.pathsep.join(filter(None, (str(PROJECT), env.get("PYTHONPATH"))))
    if args.images:
        env["FW_A2A_IMAGES"] = str(args.images.resolve())
    try:
        command = [args.webots, "--batch", "--stdout", "--stderr", f"--mode={args.mode}"]
        if args.no_rendering:
            command.append("--no-rendering")
        with TemporaryDirectory(prefix="webots-fixed-wing-") as temporary:
            if args.mission:
                return _launch_mission(args, environment, env, Path(temporary), command,
                                       on_preflight=on_preflight, dry_run=dry_run)
            args.log.parent.mkdir(parents=True, exist_ok=True)
            if args.images:
                args.images.mkdir(parents=True, exist_ok=True)
            config, state, segments, _ = _load_fixture(config_path, fixture)
            world = _stage_world(Path(temporary), environment, config,
                                 observe(config, state, segments[0][1]))
            process = subprocess.run([*command, str(world)], env=env, check=False)
            return process.returncode
    except (KeyError, OSError, OverflowError, TypeError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
