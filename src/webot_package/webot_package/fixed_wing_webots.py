"""Source-tree Webots launcher for fixed-wing fixtures and opt-in V1 missions."""

import argparse
from dataclasses import asdict
from itertools import repeat
import json
from math import atan2, dist, hypot, isclose, radians, sqrt
import os
from pathlib import Path
import re
import signal
import subprocess
from tempfile import TemporaryDirectory
import traceback

from .fixed_wing_model import Command, Config, observe, step, trim_state
from .fixed_wing_guidance import update
from .fixed_wing_mission import decision_record, load_run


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


def _stage_world(project, environment, config, snapshot):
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
    (project / "protos" / PROTO).symlink_to(PROJECT / "protos" / PROTO)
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


def _execute_mission(supervisor, run, log, cancel, capture, images, render):
    """Apply each command once and score guidance only after pose verification."""
    tick, committed = None, None
    try:
        step_ms = supervisor.getBasicTimeStep()
        aircraft = run.plan.aircraft
        if step_ms / 1000 != aircraft.step_s:
            raise RuntimeError(f"model step differs from Webots basicTimeStep {step_ms} ms")
        node = supervisor.getSelf()
        translation, rotation = node.getField("translation"), node.getField("rotation")
        view = supervisor.getFromDef("FW_VIEWPOINT").getField("position") if render else None
        decision = run.initial
        snapshot = decision.tracking.snapshot
        row = _pose_row(supervisor, node, translation, rotation, snapshot, None, 0)
        _check_pose(row, aircraft.step_s)
        tick, committed = 0, snapshot.state
        _write_record(log, dict(row, record="mission_tick", guidance=decision_record(decision)))
        log.flush()
        while decision.command is not None:
            if cancel.exists():
                return _terminal("cancelled", "operator cancellation", tick, committed)
            if tick >= run.max_ticks:
                return _terminal("failed", "mission progress watchdog elapsed", tick, committed)
            command = decision.command
            candidate = step(aircraft, committed, command)
            if not _apply_step(supervisor, translation, rotation, view, candidate, step_ms):
                if cancel.exists():
                    return _terminal("cancelled", "operator cancellation", tick, committed)
                raise RuntimeError("Webots stopped before the requested boundary")
            row = _pose_row(supervisor, node, translation, rotation, candidate, command, tick + 1)
            _check_pose(row, aircraft.step_s)
            tick, committed = tick + 1, candidate.state
            try:
                decision = update(run.plan, candidate, decision.progress)
            except Exception:
                _write_record(log, dict(row, record="mission_tick", guidance=None))
                raise
            _write_record(log, dict(row, record="mission_tick", guidance=decision_record(decision)))
            if images and tick in capture:
                supervisor.exportImage(str(images / f"mission-{tick:06d}.jpg"), 92)
        status = decision.progress.status
        cause = (f"{decision.diagnostic.code}: {decision.diagnostic.message}"
                 if decision.diagnostic else "directed final gate")
        return _terminal(status, cause, tick, committed)
    except Exception as error:
        return _terminal("failed", f"{type(error).__name__}: {error}", tick, committed)


def _mission_controller(supervisor, directory):
    spec = json.loads((directory / "spec.json").read_text())
    with Path(spec["log"]).open("a", encoding="utf-8") as log:
        try:
            run = load_run(directory / "mission.json", directory / "profile.json",
                           Path(spec["environment"]), Config(**spec["aircraft"]))
            images = Path(spec["images"]) if spec["images"] else None
            final = _execute_mission(supervisor, run, log, directory / "cancel",
                                     set(spec["capture"]), images, spec["render"])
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


def _launch_mission(args, environment, env, directory, command):
    """Snapshot supplied files and preflight before starting the simulator."""
    for name in ("mission", "profile"):
        (directory / f"{name}.json").write_bytes(getattr(args, name).read_bytes())
    overrides = json.loads(args.aircraft_config.read_text()) if args.aircraft_config else {}
    if not isinstance(overrides, dict) or any(type(value) not in (int, float) for value in overrides.values()):
        raise ValueError("--aircraft-config requires an object of numeric FW-A1 Config fields")
    aircraft = Config(**overrides)
    run = load_run(directory / "mission.json", directory / "profile.json", environment, aircraft)
    capture = sorted({_ticks(seconds, aircraft.step_s, "--capture-at times")
                      for seconds in args.capture_at})
    world = _stage_world(directory, run.environment, aircraft, run.initial.tracking.snapshot)
    log_path = args.log.resolve()
    spec = {
        "log": str(log_path), "environment": str(run.environment), "aircraft": asdict(aircraft),
        "capture": capture, "images": str(args.images.resolve()) if args.images else None,
        "render": not args.no_rendering,
    }
    (directory / "spec.json").write_text(json.dumps(spec))
    with log_path.open("w", encoding="utf-8") as log:
        _write_record(log, run.metadata())
    env["FW_A3B_MISSION_DIR"] = str(directory)
    return _run_mission_process([*command, str(world)], env, directory, log_path)


def main():
    """Stage a fixed-wing project without touching the multirotor world."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--environment", default="earth_aerial.wbt",
                        help="Earth world basename in worlds/ or an absolute world path")
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--fixture", help="fixture from --config (default: east)")
    selection.add_argument("--mission", type=Path, help="V1 geographical mission JSON")
    parser.add_argument("--profile", type=Path, help="V1 execution profile JSON for --mission")
    parser.add_argument("--config", type=Path, help="fixture configuration JSON")
    parser.add_argument("--aircraft-config", type=Path, help="FW-A1 Config field overrides (mission only)")
    parser.add_argument("--log", type=Path, required=True, help="output JSON Lines file")
    parser.add_argument("--images", type=Path, help="output directory for viewport screenshots")
    parser.add_argument("--capture-at", action="append", type=float, default=[],
                        help="mission simulation second for a viewport capture (repeatable)")
    parser.add_argument("--mode", choices=("fast", "realtime"), default="realtime")
    parser.add_argument("--no-rendering", action="store_true")
    parser.add_argument("--webots", default="webots")
    args = parser.parse_args()
    if args.images and args.no_rendering:
        parser.error("--images requires rendering")
    if bool(args.mission) != bool(args.profile):
        parser.error("--mission and --profile must be supplied together")
    if args.mission and args.config:
        parser.error("--config is fixture-only; use --aircraft-config in mission mode")
    if not args.mission and (args.aircraft_config or args.capture_at):
        parser.error("--aircraft-config and --capture-at require mission mode")
    if args.capture_at and not args.images:
        parser.error("--capture-at requires --images")

    environment = Path(args.environment)
    if not environment.is_absolute():
        if environment.name != args.environment:
            parser.error("use a world basename or an absolute path")
        environment = PROJECT / "worlds" / environment
    args.log.parent.mkdir(parents=True, exist_ok=True)
    fixture, config_path = args.fixture or "east", args.config or FIXTURES
    env = dict(os.environ, FW_A2A_FIXTURE=fixture, FW_A2A_CONFIG=str(config_path.resolve()),
               FW_A2A_LOG=str(args.log.resolve()), PYTHONDONTWRITEBYTECODE="1",
               FW_A2A_RENDER="0" if args.no_rendering else "1")
    env.pop("FW_A2A_IMAGES", None)
    env.pop("FW_A3B_MISSION_DIR", None)
    env["PYTHONPATH"] = os.pathsep.join(filter(None, (str(PROJECT), env.get("PYTHONPATH"))))
    if args.images:
        args.images.mkdir(parents=True, exist_ok=True)
        env["FW_A2A_IMAGES"] = str(args.images.resolve())
    try:
        command = [args.webots, "--batch", "--stdout", "--stderr", f"--mode={args.mode}"]
        if args.no_rendering:
            command.append("--no-rendering")
        with TemporaryDirectory(prefix="webots-fixed-wing-") as temporary:
            if args.mission:
                return _launch_mission(args, environment, env, Path(temporary), command)
            config, state, segments, _ = _load_fixture(config_path, fixture)
            world = _stage_world(Path(temporary), environment, config,
                                 observe(config, state, segments[0][1]))
            process = subprocess.run([*command, str(world)], env=env, check=False)
            return process.returncode
    except (KeyError, OSError, OverflowError, TypeError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
