"""Resolve and run a V1 mission through its existing native Webots launcher."""

import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from math import isfinite
import os
from pathlib import Path
import re
import sys
from tempfile import NamedTemporaryFile

from .environmental_wind import disturbance_path
from .fixed_wing_disturbance import DEFAULT_RESPONSE, response_path
from .environmental_disturbance import parse_environment
from .slam_payload_config import _load, resolve_payload
from .slam_sensor_config import resolve_sensors
from .mission_contract import load_mission, load_profile

CONFIGURATIONS = Path(__file__).resolve().parents[1] / "resource" / "mission_configurations"
NUMERIC_SETTINGS = {
    "max_tilt_deg": ("--max-tilt-deg", 25),
    "max_horizontal_accel": ("--max-horizontal-accel", 4.5),
    "max_reference_slew_mps2": ("--max-reference-slew-mps2", 1.3),
}
FLAGS = ("experimental_speed", "experimental_headroom", "tangent_yaw_feedforward")
CONFIG_KEYS = {"version", "id", "platform", "executor", "settings"}


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def select_executor(platform, executor):
    if platform == "fixed_wing":
        if executor not in (None, "fixed-wing"):
            raise ValueError(f"executor {executor!r} is incompatible with fixed_wing")
        return "fixed-wing", "fw-default"
    if platform == "multirotor":
        if executor not in (None, "velocity", "unified"):
            raise ValueError(f"executor {executor!r} is incompatible with multirotor")
        return (("unified", "mc-unified") if executor == "unified"
                else ("velocity", "mc-conservative"))
    raise ValueError(f"unknown platform {platform!r}")


def configuration(name, platform, executor, profile):
    if not re.fullmatch(r"[a-z][a-z0-9-]*", name):
        raise ValueError(f"invalid configuration identifier {name!r}")
    source = CONFIGURATIONS / f"{name}.json"
    if not source.is_file():
        raise ValueError(f"unknown configuration {name!r}; see {CONFIGURATIONS}")
    config = json.loads(source.read_text())
    if (not isinstance(config, dict) or config.keys() != CONFIG_KEYS or config["id"] != name
            or type(config["version"]) is not int or config["version"] != 1):
        raise ValueError(f"invalid version-1 configuration {name!r}")
    if (config["platform"], config["executor"]) != (platform, executor):
        raise ValueError(f"configuration {name!r} is incompatible with {platform}/{executor}")
    settings = config["settings"]
    if not isinstance(settings, dict) or settings.keys() - (
            NUMERIC_SETTINGS.keys() | set(FLAGS) | {"profile_reference_ceiling_mps"}):
        raise ValueError(f"invalid settings in configuration {name!r}")
    if settings and executor != "velocity":
        raise ValueError(f"configuration {name!r} has velocity-only settings")
    args = []
    for key, (option, upper) in NUMERIC_SETTINGS.items():
        if key in settings:
            value = settings[key]
            if type(value) not in (int, float) or not isfinite(value) or not 0 < value <= upper:
                raise ValueError(f"configuration {name!r}: {key} must be positive and at most {upper}")
            args += [option, str(value)]
    for flag in FLAGS:
        if flag in settings and type(settings[flag]) is not bool:
            raise ValueError(f"configuration {name!r}: {flag} must be boolean")
        if settings.get(flag) and (flag != "tangent_yaw_feedforward"
                                   or profile.heading.type == "path_tangent"):
            args.append("--" + flag.replace("_", "-"))
    if settings.get("experimental_headroom") and not settings.get("experimental_speed"):
        raise ValueError(f"configuration {name!r}: headroom requires experimental speed")
    if "profile_reference_ceiling_mps" in settings:
        required = settings["profile_reference_ceiling_mps"]
        if type(required) not in (int, float) or not isfinite(required) or not 0 < required <= 7:
            raise ValueError(f"configuration {name!r}: invalid profile reference ceiling")
        if profile.speed.max_mps != required:
            raise ValueError(f"configuration {name!r} requires profile speed.max_mps={required:g}; "
                             f"profile declares {profile.speed.max_mps:g}")
    return dict(config, source=str(source), sha256=digest(source)), args


def check_destination(path, *, directory=False):
    if path.exists():
        if (path.is_dir() if directory else path.is_file()) and os.access(path, os.W_OK):
            if directory or os.access(path.parent, os.W_OK | os.X_OK):
                return
        raise ValueError(f"output destination is not a writable {'directory' if directory else 'file'}: {path}")
    ancestor = next(p for p in path.parents if p.exists())
    if not ancestor.is_dir() or not os.access(ancestor, os.W_OK | os.X_OK):
        raise ValueError(f"output destination has no writable parent directory: {path}")


def save_manifest(path, manifest):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="w", dir=path.parent, prefix=".mission-",
                            encoding="utf-8", delete=False) as stream:
        temporary = Path(stream.name)
        try:
            json.dump(manifest, stream, indent=2, allow_nan=False)
            stream.write("\n")
            stream.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", required=True, type=Path)
    parser.add_argument("--profile", required=True, type=Path)
    parser.add_argument("--platform", choices=("fixed_wing", "multirotor"),
                        help="optional assertion against the authored profile")
    parser.add_argument("--executor", choices=("fixed-wing", "velocity", "unified"))
    parser.add_argument("--configuration", help="named resource; defaults to the selected executor's defaults")
    parser.add_argument("--environment", default="earth_aerial.wbt", help="audited world basename or absolute path")
    parser.add_argument("--sensors", help="native payload sensor acquisition name or JSON")
    parser.add_argument("--ros-payload", action="store_true", help="publish the native payload on ROS 2")
    parser.add_argument("--ros-bag", type=Path, help="record the published payload as a new MCAP bag")
    parser.add_argument("--estimator-enable-time", type=float, help="metadata boundary in simulation seconds")
    parser.add_argument("--evaluation-start", type=float, help="metadata boundary in simulation seconds")
    parser.add_argument("--imu-profile")
    parser.add_argument("--imu-seed", type=int)
    parser.add_argument("--payload", help="SLAM mount name or custom JSON path")
    parser.add_argument("--disturbance", help="fixed-wing disturbance name or V1/V2 JSON path")
    parser.add_argument("--disturbance-seed", type=int)
    parser.add_argument("--disturbance-response", help="response name, JSON path, or disabled")
    parser.add_argument("--aircraft-config", type=Path, help="fixed-wing only: explicit FW-A1 Config JSON overrides")
    parser.add_argument("--mode", choices=("fast", "realtime"))
    rendering = parser.add_mutually_exclusive_group()
    rendering.add_argument("--render", dest="render", action="store_true", default=None)
    rendering.add_argument("--no-rendering", dest="render", action="store_false")
    parser.add_argument("--images", type=Path)
    parser.add_argument("--capture-at", type=float, action="append", default=[])
    parser.add_argument(
        "--log",
        required=True,
        type=Path,
        help="Native flight JSONL path (prefer artifacts/experiments/<run>/flight.jsonl)",
    )
    parser.add_argument("--manifest", type=Path, help="defaults to <log>.manifest.json")
    parser.add_argument("--webots", default="webots")
    parser.add_argument("--altitude-diagnostics", action="store_true",
                        help="record native multirotor velocity altitude-hold internals")
    parser.add_argument("--dry-run", action="store_true", help="validate, print the manifest and exit without Webots")
    args = parser.parse_args(argv)

    manifest = {}
    bridge = None
    try:
        if args.ros_bag and not args.ros_payload:
            raise ValueError("--ros-bag requires --ros-payload")
        if args.ros_payload and not args.sensors:
            raise ValueError("--ros-payload requires --sensors")
        for boundary in (args.estimator_enable_time, args.evaluation_start):
            if boundary is not None and (not isfinite(boundary) or boundary < 0):
                raise ValueError("lifecycle boundaries must be finite nonnegative seconds")
        if (args.estimator_enable_time is not None and args.evaluation_start is not None
                and args.evaluation_start < args.estimator_enable_time):
            raise ValueError("evaluation start precedes estimator enable")
        bag = args.ros_bag.resolve() if args.ros_bag else None
        sources = {key: {"path": str(path.resolve()), "sha256": digest(path)}
                   for key, path in (("mission", args.mission), ("profile", args.profile))}
        mission, profile = load_mission(args.mission), load_profile(args.profile)
        platform = profile.platform
        if args.platform and args.platform != platform:
            raise ValueError(f"requested platform {args.platform!r} conflicts with profile platform {platform!r}")
        executor, default_configuration = select_executor(platform, args.executor)
        config, options = configuration(args.configuration or default_configuration, platform, executor, profile)
        fixed = executor == "fixed-wing"
        if args.altitude_diagnostics and executor != "velocity":
            raise ValueError("--altitude-diagnostics requires the multirotor velocity executor")
        if (args.disturbance_seed is not None or args.disturbance_response) and not args.disturbance:
            raise ValueError("seed and response options require --disturbance")
        if args.disturbance:
            if not fixed:
                raise ValueError("--disturbance requires the fixed-wing executor")
            path = disturbance_path(args.disturbance)
            data = path.read_bytes()
            space = parse_environment(data,args.disturbance_seed)
            sources["disturbance"] = {"path": str(path), "sha256": sha256(data).hexdigest()}
            response = args.disturbance_response or (DEFAULT_RESPONSE if space.fluctuates else "disabled")
            if response != "disabled":
                rp = response_path(response)
                sources["disturbance_response"] = {"path": str(rp), "sha256": digest(rp)}
        if args.payload is not None:
            _, mount, assembly = resolve_payload(args.payload)
            sources.update(payload=mount.metadata(), payload_assembly=assembly.metadata())
            if not fixed:
                _, attachment, _ = _load("mc-mavic", "attachments")
                sources["payload_attachment"] = attachment.metadata()
        if args.aircraft_config and not fixed:
            raise ValueError("--aircraft-config requires the fixed-wing executor")
        if args.aircraft_config:
            sources["aircraft_config"] = {"path": str(args.aircraft_config.resolve()),
                                          "sha256": digest(args.aircraft_config)}
        mode = args.mode or ("realtime" if fixed else "fast")
        render = fixed if args.render is None else args.render
        if args.sensors is None and (args.imu_profile is not None or args.imu_seed is not None):
            raise ValueError("IMU options require --sensors")
        if args.sensors is not None:
            if args.payload is None:
                raise ValueError("--sensors requires --payload")
            sensor_metadata, sensor_sources = resolve_sensors(args.sensors, args.imu_profile, args.imu_seed,
                                                              render=render)
            sources.update({name: source.metadata() for name, source in sensor_sources.items()})
        if args.images and not render:
            raise ValueError("--images requires rendering; use --render")
        if args.capture_at and not args.images:
            raise ValueError("--capture-at requires --images")
        if any(not isfinite(seconds) or not isfinite(seconds / .008) for seconds in args.capture_at):
            raise ValueError("--capture-at requires finite simulation times")
        log = args.log.resolve()
        manifest_path = args.manifest.resolve() if args.manifest else log.with_name(log.name + ".manifest.json")
        images = args.images.resolve() if args.images else None
        environment_input = Path(args.environment)
        environment_path = (environment_input if environment_input.is_absolute() else
                            CONFIGURATIONS.parents[1] / "worlds" / environment_input)
        protected = ({Path(source["path"]) for source in sources.values()}
                     | {Path(config["source"]).resolve(), environment_path.resolve()})
        destinations = [log, manifest_path] + ([images] if images else [])
        if args.sensors is not None and sensor_metadata["configuration"]["camera"]["enabled"]:
            image_directory = log.with_name(log.name + ".sensors")
            if image_directory in destinations or any(image_directory in path.parents for path in destinations):
                raise ValueError("camera recording directory conflicts with other outputs")
            destinations.append(image_directory)
        if args.payload is not None and not fixed:
            trace = log.with_name(log.name + ".payload.jsonl")
            destinations.append(trace)
        if (set(destinations) & protected or len(set(destinations)) != len(destinations)
                or log in manifest_path.parents or manifest_path in log.parents
                or images and any(path in images.parents for path in (log, manifest_path))):
            raise ValueError("output destinations must be distinct and cannot replace inputs or required directories")
        if args.ros_payload and any(path.exists() or path.is_symlink() for path in destinations):
            raise ValueError("ROS payload runs require fresh output paths")
        if bag and (bag.exists() or any(bag == p or bag in p.parents or p in bag.parents
                                       for p in set(destinations) | protected)):
            raise ValueError("ROS bag directory must be new and disjoint from inputs and other outputs")
        if images:
            for seconds in args.capture_at:
                prefix = "mission" if fixed else "mc"
                image = images / f"{prefix}-{round(seconds / .008):06d}.jpg"
                if image.resolve() in protected | {log, manifest_path}:
                    raise ValueError(f"viewport capture would overwrite an input or output: {image}")
                check_destination(image.resolve())
        for path in (log, manifest_path):
            check_destination(path)
        if images:
            check_destination(images, directory=True)

        command = ["--mission", sources["mission"]["path"], "--profile", sources["profile"]["path"],
                   "--environment", args.environment, "--log", str(log), "--mode", mode,
                   "--webots", args.webots]
        if images:
            command += ["--images", str(images)]
        for time in args.capture_at:
            command += ["--capture-at", str(time)]
        if fixed:
            from . import fixed_wing_webots as launcher
            if not render:
                command.append("--no-rendering")
            if args.disturbance:
                command += ["--disturbance", sources["disturbance"]["path"]]
                if args.disturbance_seed is not None:
                    command += ["--disturbance-seed", str(args.disturbance_seed)]
                if args.disturbance_response:
                    command += ["--disturbance-response", sources.get(
                        "disturbance_response", {"path": "disabled"})["path"]]
            if args.aircraft_config:
                command += ["--aircraft-config", sources["aircraft_config"]["path"]]
        else:
            try:
                from . import multirotor_webots as launcher
            except ImportError as error:
                raise ValueError(f"source the ROS Jazzy and workspace overlays for multirotor: {error}") from error
            command += ["--executor", executor, *options]
            if args.altitude_diagnostics:
                command.append("--altitude-diagnostics")
            if render:
                command.append("--render")

        if args.payload is not None:
            command += ["--payload", sources["payload"]["path"]]
        if args.sensors is not None:
            command += ["--sensors", sources["sensors"]["path"]]
            if args.imu_profile is not None:
                command += ["--imu-profile", sources["imu_profile"]["path"]]
            if args.imu_seed is not None:
                command += ["--imu-seed", str(args.imu_seed)]

        def prepared(native, path):
            nonlocal bridge
            hashes = ({"mission": native["mission_sha256"], "profile": native["profile_sha256"]}
                      if fixed else native["hashes"])
            if any(hashes[key] != sources[key]["sha256"] for key in ("mission", "profile")):
                raise ValueError("mission or profile changed during preflight; retry with stable inputs")
            if args.aircraft_config and digest(args.aircraft_config) != sources["aircraft_config"]["sha256"]:
                raise ValueError("aircraft configuration changed during preflight")
            if args.disturbance and native["disturbance"]["sha256"] != sources["disturbance"]["sha256"]:
                raise ValueError("disturbance changed during preflight")
            if "disturbance_response" in sources and (
                    native["disturbance_response"]["sha256"] != sources["disturbance_response"]["sha256"]):
                raise ValueError("disturbance response changed during preflight")
            if args.payload is not None and (native["payload"]["mount_source"] != sources["payload"]
                    or native["payload"]["assembly_source"] != sources["payload_assembly"]):
                raise ValueError("payload configuration changed during preflight")
            if "payload_attachment" in sources and (
                    native["payload"]["attachment_source"] != sources["payload_attachment"]):
                raise ValueError("payload attachment changed during preflight")
            if args.sensors is not None:
                resolved_sensors = native["sensors"]
                if resolved_sensors["sensor_source"] != sources["sensors"] or (
                    "imu_profile" in sources and resolved_sensors["imu"]["source"] != sources["imu_profile"]
                ):
                    raise ValueError("sensor configuration changed during preflight")
            manifest.update({
                "version": 1, "mission_id": mission.id, "profile_id": profile.id, "inputs": sources,
                "platform": platform, "executor": executor, "heading": asdict(profile.heading),
                "speed": asdict(profile.speed), "configuration": config, "resolved": native,
                "environment": native["environment"], "frame": asdict(mission.frame),
                **({"registered_site": native["registered_site"]} if "registered_site" in native else {}),
                "geometry": {"length_m": path.length, "segment_ids": [s.id for s in path.segments],
                             "closed_section_laps": [s.laps for s in path.sections if s.closed]},
                "mission_subset": ["line", "arc", "orbit", "circuit", "rounded_waypoints"]
                                  + (["stop_waypoint", "hover", "vertical_takeoff", "vertical_land"]
                                     if executor == "velocity" and not fixed else []),
                "runtime": {"mode": mode, "render": render, "capture_at_s": args.capture_at,
                            "images": str(images) if images else None, "log": str(log),
                            "manifest": str(manifest_path),
                            "invocation": [sys.executable, "-m", launcher.__name__, *command]},
                "validation": {"preflight": "passed", "diagnostics": [],
                               "deferred": ["Webots availability and assets", "physical runtime behavior"]},
                "status": "preflight_only" if args.dry_run else "launching", "exit_status": None,
            })
            if args.ros_payload:
                from .payload_ros import LiveBridge, provenance
                manifest["ros_payload"] = dict(provenance(native), bag=str(bag) if bag else None,
                                               domain_id=os.environ.get("ROS_DOMAIN_ID", "0"))
                manifest["lifecycle"] = {"simulation_start_s": 0, "estimator_executed": False,
                                         "planned_estimator_enable_s": args.estimator_enable_time,
                                         "planned_evaluation_start_s": args.evaluation_start}
                if not args.dry_run:
                    trace_path = Path(native["payload"].get("trace", log))
                    bridge = LiveBridge(native, trace_path, bag)
                    bridge.start()
            if args.dry_run:
                print(json.dumps(manifest, indent=2, allow_nan=False))
            else:
                save_manifest(manifest_path, manifest)

        def full_flight_terminal(record):
            manifest["flight_terminal"] = {key: value for key, value in record.items() if key != "record"}

        terminal_hook = ({"on_terminal": full_flight_terminal}
                         if executor == "velocity" and mission.items[0].type == "vertical_takeoff" else {})
        status = 1
        try:
            status = launcher.main(command, on_preflight=prepared, dry_run=args.dry_run, **terminal_hook)
        except SystemExit as error:
            status = error.code
        except KeyboardInterrupt:
            status = 130
        finally:
            if bridge:
                try:
                    manifest["ros_payload"]["delivery"] = bridge.close()
                except ValueError as error:
                    manifest["ros_payload"]["error"] = str(error)
                    print(str(error), file=sys.stderr)
                    status = status or 1
        if manifest and not args.dry_run:
            manifest.update(status={0: "complete", 130: "cancelled"}.get(status, "failed"), exit_status=status)
            save_manifest(manifest_path, manifest)
        return status
    except (ValueError, OSError, OverflowError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
