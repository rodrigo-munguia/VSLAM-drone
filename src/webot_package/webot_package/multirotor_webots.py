"""Dedicated source-tree launcher for physical multirotor velocity experiments."""

import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from math import hypot, isfinite
import os
from pathlib import Path
import re
import signal
import subprocess
from tempfile import TemporaryDirectory
from types import SimpleNamespace

from geometry_msgs.msg import Twist

from .multirotor_payload import run_attached, stage_payload
from .multirotor_authority import HorizontalAuthority
from .multirotor_reference import ContinuousReference, Schedule
from .mission_contract import load_mission, load_profile
from .multirotor_guidance import (
    ALTITUDE_GAIN, CLIMB_LIMIT, DEFAULT_REFERENCE_SLEW, Guidance, Observation, OVERSPEED_DURATION_S, overspeed_limit,
    prepare, validate_reference_slew,
)
from .multirotor_mixed import MixedGuidance, MixedPlan
from .multirotor_site import EARTH_SITE, WORLDS, resolve_site
from .webot_robot_driver import (
    G_ACCEL, K_VEL_P, MavicDriver, enu_accel_to_body,
)

PROJECT = Path(__file__).resolve().parents[1]
DT = 0.008
EXIT = {"complete": 0, "failed": 1, "cancelled": 130}
# Close chase view along a fixed world-space direction.
DEFAULT_ENVIRONMENT = WORLDS / EARTH_SITE.world
CAMERA_OFFSET = (-0.8, -1.3, 0.65)
CAMERA_ORIENTATION = "-0.188243899 0.336874584 0.922539836 1.089220604"


def write(log, row):
    log.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")


def load(directory, authority=HorizontalAuthority(), experimental_speed=False, experimental_headroom=False,
         *, velocity_heading=False, site=EARTH_SITE):
    mission = load_mission(directory / "mission.json")
    profile = load_profile(directory / "profile.json")
    return prepare(mission, profile, accel_limit=authority.accel_mps2,
                   tilt_limit=authority.tilt_rad, gravity=G_ACCEL,
                   experimental_speed=experimental_speed, experimental_headroom=experimental_headroom,
                   tangent_heading=velocity_heading, mixed_actions=velocity_heading, site=site), profile


class TickReference:
    """Produce one command from one observation, or brake on a missed decision."""

    def __init__(self, directory, guidance, log, fault, *, gyro=None, altitude_diagnostics=False):
        self.directory, self.guidance, self.log, self.fault = directory, guidance, log, fault
        self.gyro = gyro
        self.altitude_diagnostics = altitude_diagnostics
        self.altitude_sample = None
        self.previous = None
        self.failure = None
        self.braking_since = None
        self.flight_driver = None
        self.aircraft_node = None

    def finish(self, time, status, cause):
        terminal = {"record": "terminal", "time": time, "status": status, "cause": cause}
        if self.flight_driver is not None:
            terminal.update(flight_phase=self.guidance.phase,
                            terminal_context=self.guidance.terminal_context or self.guidance.phase,
                            motors_armed=self.guidance.motors_armed)
        write(self.log, terminal)
        self.log.flush()
        result = self.directory / "result.tmp"
        result.write_text(json.dumps(terminal))
        result.replace(self.directory / "result")

    def record_altitude(self, **driver_state):
        if self.altitude_sample is not None:
            write(self.log, dict(self.altitude_sample, driver=driver_state))

    def __call__(self, time, position, velocity, attitude, yaw_rate):
        if self.altitude_diagnostics:
            self.altitude_sample = None
        directory = self.directory
        tick = round(time / DT)
        command = Twist()
        contact = self.aircraft_node is not None and any(
            abs(point.getPoint()[2] - self.guidance.plan.site.pad_surface_z_m) <= .03
            for point in self.aircraft_node.getContactPoints(True)
        )
        nav = Observation(time, position, velocity, attitude, yaw_rate, contact)
        if (directory / "result").exists():
            return command
        if self.previous is None or tick % 16 == 0:
            (directory / "heartbeat").touch()
        interval = time - self.previous if self.previous is not None else None
        self.previous = time
        try:
            if self.failure is not None:
                raise RuntimeError(self.failure)
            if self.guidance.phase == "tracking" and self.fault == "producer":
                raise RuntimeError("injected reference producer failure")
            if self.guidance.phase == "tracking" and self.fault == "controller":
                os._exit(1)
            if self.guidance.phase == "tracking" and self.fault == "stale":
                nav = Observation(time - DT, position, velocity, attitude, yaw_rate)
            enu, climb, yaw, reference, projection = self.guidance.tick(
                nav, cancel=(directory / "cancel").exists())
        except Exception as error:
            if self.failure is None:
                self.failure = str(error)
                self.braking_since = time
                self.guidance.speed_trim = 0.0
                write(self.log, {"record": "fault", "time": time, "cause": self.failure,
                                 "applied_body": [0, 0, 0], "applied_yaw_rate": 0})
                self.log.flush()
            if all(map(isfinite, (*position, *velocity, *attitude))):
                write(self.log, {"record": "fault_braking", "time": time,
                                 "position": position, "velocity": velocity, "attitude": attitude,
                                 "applied_body": [0, 0, 0], "applied_yaw_rate": 0})
            if time - self.braking_since >= 3:
                self.finish(time, "failed", self.failure)
            return command

        body = enu_accel_to_body(*enu, attitude[2])
        measured_body = enu_accel_to_body(*velocity[:2], attitude[2])
        command.linear.x, command.linear.y, command.linear.z = *body, climb
        command.angular.z = yaw
        law = self.guidance
        phase = law.phase
        if self.flight_driver is not None:
            self.flight_driver.set_native_flight_state(
                law.motors_armed, law.plan.site.touchdown_z_m if law.landing_started else None
            )
        write(self.log, {
            "record": "tick", "tick": tick, "state_time": time, "guidance_time": time,
            "generation_time": time, "application_time": time, "webots_time": time,
            "interval": interval, "command_age": 0, "phase": phase,
            "position": position, "velocity": velocity, "attitude": attitude, "yaw_rate": yaw_rate,
            **({"body_angular_velocity": self.gyro.getValues()} if self.gyro is not None else {}),
            "command_enu": enu, "command_body": body, "measured_body": measured_body,
            "climb_command": climb, "yaw_command": yaw, "heading_ref": law.heading,
            **({"tangent_heading": law.heading_diagnostics} if law.tangent_heading else {}),
            "reference": asdict(reference), "progress": law.progress, "laps": law.laps,
            **({"mixed": law.mixed_diagnostics} if isinstance(law, MixedGuidance) else {}),
            "projection": asdict(projection) if projection else None, "events": law.events,
            "speed_limited": abs(hypot(*enu) - law.profile.speed.max_mps) < 1e-6,
            **({"reference_headroom": law.reference_diagnostics} if law.record_reference else {}),
            "controller_accel_requested": K_VEL_P * hypot(*(a - b for a, b in zip(body, measured_body))),
        })
        if self.altitude_diagnostics and phase != "hold":
            altitude_error = law.altitude - position[2]
            self.altitude_sample = {
                "record": "altitude", "tick": tick, "time": time,
                "block": law.block if isinstance(law, MixedGuidance) else 0,
                "item_id": (law.mixed_diagnostics["item_id"] if isinstance(law, MixedGuidance)
                            else reference.source_item_id),
                "authored_altitude_m": law.altitude, "target_world_m": law.altitude,
                "error_m": altitude_error, "gain_per_s": ALTITUDE_GAIN,
                "raw_command_mps": ALTITUDE_GAIN * altitude_error,
                "command_limit_mps": CLIMB_LIMIT, "limited_command_mps": climb,
            }
        if law.status is not None and self.braking_since is None:
            self.braking_since = time
        if phase in ("hold", "landed"):
            self.finish(time, law.status, law.cause)
        elif (self.flight_driver is None or phase == "braking") and self.braking_since is not None and time - self.braking_since > 14:
            self.finish(time, "failed", f"{law.cause}; braking did not settle")
        return command


class UnifiedTickReference(TickReference):
    """Native synchronized sample and ledger, using the A4a process lifecycle."""

    def __call__(self, time, position, velocity, attitude, yaw_rate):
        law = self.guidance
        if law.done:
            return self.last_reference
        obs = Observation(time, position, velocity, attitude, yaw_rate)
        tick = round(time / DT)
        interval = time - self.previous if self.previous is not None else None
        if self.previous is None or tick % 16 == 0:
            (self.directory / "heartbeat").touch()
        self.previous = time
        fault = None
        if law.phase == "tracking" and law.status is None:
            if self.fault == "controller":
                os._exit(1)
            if self.fault == "stale":
                fault = "stale observation timestamp"
            if self.fault == "producer":
                fault = "injected reference producer failure"
        try:
            reference = law.tick(obs, cancel=(self.directory / "cancel").exists(), fault=fault)
        except Exception as error:
            reference = law.tick(obs, fault=f"reference producer failed: {error}")
        self.last_reference = reference
        self.row = {
            "record": "tick", "tick": tick, "state_time": time, "guidance_time": time,
            "generation_time": time, "application_time": time, "webots_time": time,
            "interval": interval, "command_age": 0, "phase": law.phase,
            "position": position, "velocity": velocity, "attitude": attitude, "yaw_rate": yaw_rate,
            "heading_ref": law.heading, "reference": asdict(reference),
            "progress": law.progress, "laps": law.laps, "lead": law.lead,
            "projection": asdict(law.projection) if law.projection else None,
            "events": law.events,
        }
        return reference

    def record_authority(self, **values):
        if (self.directory / "result").exists():
            return
        write(self.log, dict(self.row, authority=values))
        if self.guidance.done and not (self.directory / "result").exists():
            self.finish(self.row["state_time"], self.guidance.status, self.guidance.cause)


def run_controller(robot):
    directory = Path(os.environ["MC_A4A_DIR"])
    spec = json.loads((directory / "spec.json").read_text())
    authority = HorizontalAuthority(**spec.get("horizontal_authority", {}))
    headroom = spec.get("experimental_headroom", False)
    unified = spec.get("executor") == "unified"
    _, site = resolve_site(spec["environment"])
    path, profile = load(directory, authority, spec.get("experimental_speed", False), headroom,
                         velocity_heading=not unified, site=site)
    full_flight = isinstance(path, MixedPlan) and path.takeoff is not None
    driver = MavicDriver()
    with Path(spec["log"]).open("a", encoding="utf-8") as log:
        altitude_sink = None
        if unified:
            source = UnifiedTickReference(directory, ContinuousReference(path, profile, DT), log, spec["fault"])
            sink = source.record_authority
        else:
            guidance_type = MixedGuidance if isinstance(path, MixedPlan) else Guidance
            guide = guidance_type(path, profile, DT, experimental_headroom=headroom,
                             reference_slew=spec.get("reference_slew_mps2"),
                             tangent_yaw_feedforward=spec.get("tangent_yaw_feedforward", False))
            gyro = robot.getDevice("gyro") if guide.tangent_heading else None
            diagnose = spec.get("altitude_diagnostics", False)
            source = TickReference(directory, guide, log, spec["fault"], gyro=gyro,
                                   altitude_diagnostics=diagnose)
            if diagnose:
                altitude_sink = source.record_altitude
            sink = None
            if spec.get("authority"):
                def sink(**values):
                    write(log, {"record": "authority", "time": source.previous, **values})
        driver.init(SimpleNamespace(robot=robot), {}, tick_reference=source,
                    native_unified=unified, authority_sink=sink, horizontal_authority=authority,
                    altitude_sink=altitude_sink, native_full_flight=full_flight)
        if full_flight:
            source.flight_driver, source.aircraft_node = driver, robot.getSelf()
        if spec.get("payload"):
            try:
                run_attached(robot, driver, directory, spec)
            except (RuntimeError, ValueError, OSError) as error:
                terminal = {"record": "terminal", "status": "failed", "time": robot.getTime(),
                            "cause": f"payload attachment: {error}"}
                write(log, terminal)
                (directory / "result").write_text(json.dumps(terminal))
                robot.simulationQuit(1)
        else:
            while robot.step(8) != -1:
                driver.step()


def run_monitor(robot):
    directory = Path(os.environ["MC_A4A_DIR"])
    spec = json.loads((directory / "spec.json").read_text())
    heartbeat, result = directory / "heartbeat", directory / "result"
    stamp, last_update = None, 0.0
    captures = set(spec["captures"])
    if captures:
        camera = robot.getFromDef("A4A_VIEW").getField("position")
        aircraft = robot.getFromDef("A4A_MAVIC")
    while robot.step(8) != -1:
        time = robot.getTime()
        tick = round(time / DT)
        if captures:
            camera.setSFVec3f([value + offset for value, offset in zip(aircraft.getPosition(), CAMERA_OFFSET)])
        if tick in captures:
            robot.exportImage(str(Path(spec["images"]) / f"mc-{tick:06d}.jpg"), 92)
        if result.exists():
            robot.simulationQuit(EXIT[json.loads(result.read_text())["status"]])
            return
        if tick % 16:
            continue
        if heartbeat.exists() and heartbeat.stat().st_mtime_ns != stamp:
            stamp = heartbeat.stat().st_mtime_ns
            last_update = time
        if time - last_update > (5 if stamp is None else 0.6):
            result.write_text(json.dumps({"record": "terminal", "time": time, "status": "failed",
                                          "cause": "native controller heartbeat expired"}))
            robot.simulationQuit(1)
            return


def stage(directory, capture=False, *, source=DEFAULT_ENVIRONMENT, payload=None, supervisor=False):
    world = source.read_text()
    world, count = re.subn(r'controller "<extern>"', 'controller "mc_a4a"', world)
    if count != 1:
        raise ValueError("expected exactly one native Mavic instance")
    if payload is not None:
        world, inserted = re.subn(r"(?m)^(Mavic2Pro \{\n)", lambda m: m[0] +
                                  f"  supervisor TRUE\n  bodySlot [\n{payload}\n  ]\n", world)
        if inserted != 1:
            raise ValueError("expected one physical Mavic attachment boundary")
    if supervisor and payload is None:
        world = world.replace("Mavic2Pro {\n", "Mavic2Pro {\n  supervisor TRUE\n", 1)
    if capture:
        world = world.replace("\nMavic2Pro {", "\nDEF A4A_MAVIC Mavic2Pro {")
        world = re.sub(r"^Viewpoint \{.*?^}",
                       f"DEF A4A_VIEW Viewpoint {{\n  orientation {CAMERA_ORIENTATION}\n"
                       "  position -0.8 -1.3 16.35\n  near 0.05\n}",
                       world, count=1, flags=re.MULTILINE | re.DOTALL)
    worlds = directory / "worlds"
    worlds.mkdir()
    for asset in source.parent.iterdir():
        if not asset.name.startswith(".") and asset.suffix != ".wbt":
            (worlds / asset.name).symlink_to(asset)
    (directory / "controllers").symlink_to(PROJECT / "controllers")
    staged = worlds / "mc_a4a.wbt"
    staged.write_text(world + '\nRobot { name "a4a_monitor" supervisor TRUE controller "mc_a4a_monitor" }\n')
    return staged, sha256(source.read_bytes()).hexdigest()


def main(argv=None, *, on_preflight=None, on_terminal=None, dry_run=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission", type=Path, required=True)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--environment", default=DEFAULT_ENVIRONMENT.name)
    parser.add_argument("--payload")
    parser.add_argument("--sensors")
    parser.add_argument("--imu-profile")
    parser.add_argument("--imu-seed", type=int)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--executor", choices=("velocity", "unified"), default="velocity")
    parser.add_argument("--max-tilt-deg", type=float, default=12.0)
    parser.add_argument("--max-horizontal-accel", type=float, default=2.5)
    parser.add_argument("--experimental-speed", action="store_true",
                        help="enable native profiles up to 5 m/s cruise and 5.5 m/s reference")
    parser.add_argument("--experimental-headroom", action="store_true",
                        help="allow a 7 m/s internal profile ceiling with a measured speed guard (velocity only)")
    parser.add_argument("--max-reference-slew-mps2", type=float,
                        help="experimental native velocity vector slew (default: 0.85, maximum: 2.0)")
    parser.add_argument("--tangent-yaw-feedforward", action="store_true",
                        help="feed forward the change in committed tangent heading (native velocity only)")
    parser.add_argument("--altitude-diagnostics", action="store_true",
                        help="record native velocity altitude-hold internals")
    parser.add_argument("--authority", action="store_true", help="record velocity executor authority telemetry")
    parser.add_argument("--mode", choices=("fast", "realtime"), default="fast")
    parser.add_argument("--render", action="store_true")
    parser.add_argument("--images", type=Path)
    parser.add_argument("--capture-at", action="append", default=[], type=float)
    parser.add_argument("--inject-fault", choices=("producer", "stale", "controller"))
    parser.add_argument("--webots", default="webots")
    args = parser.parse_args(argv)
    dry_run = dry_run or args.dry_run
    if args.sensors is not None and args.payload is None:
        parser.error("--sensors requires --payload")
    if args.sensors is None and (args.imu_profile is not None or args.imu_seed is not None):
        parser.error("IMU options require --sensors")
    if args.altitude_diagnostics and args.executor != "velocity":
        parser.error("--altitude-diagnostics requires the velocity executor")
    if args.max_reference_slew_mps2 is not None and args.executor != "velocity":
        parser.error("--max-reference-slew-mps2 requires the velocity executor")
    if args.experimental_headroom and (not args.experimental_speed or args.executor != "velocity"):
        parser.error("--experimental-headroom requires --experimental-speed and the velocity executor")
    if args.capture_at and not (args.render and args.images):
        parser.error("--capture-at requires --render and --images")
    if any(not isfinite(time) or time <= 0 or abs(time - round(time / DT) * DT) > 1e-8
           for time in args.capture_at):
        parser.error("--capture-at requires positive multiples of 0.008 simulated seconds")
    try:
        slew = args.max_reference_slew_mps2
        if slew is not None:
            validate_reference_slew(slew)
        environment, site = resolve_site(args.environment)
        if args.executor != "velocity" and site != EARTH_SITE:
            raise ValueError("the timed unified-reference executor supports only earth-aerial")
        authority = HorizontalAuthority(args.max_tilt_deg, args.max_horizontal_accel)
        with TemporaryDirectory(prefix="webots-mc-a4a-") as temporary:
            directory = Path(temporary)
            hashes = {}
            for name in ("mission", "profile"):
                content = getattr(args, name).read_bytes()
                (directory / f"{name}.json").write_bytes(content)
                hashes[name] = sha256(content).hexdigest()
            path, profile = load(directory, authority, args.experimental_speed, args.experimental_headroom,
                                 velocity_heading=args.executor == "velocity", site=site)
            if args.tangent_yaw_feedforward and profile.heading.type != "path_tangent":
                raise ValueError("--tangent-yaw-feedforward requires a path_tangent velocity profile")
            if args.executor == "unified":
                Schedule(path, profile.speed.target_mps)
            payload, scene = stage_payload(args, directory) if args.payload is not None else ({}, None)
            full_flight = isinstance(path, MixedPlan) and path.takeoff is not None
            world, world_hash = stage(directory, capture=bool(args.capture_at), source=environment,
                                      payload=scene, supervisor=full_flight)
            metadata = {"record": "metadata", "hashes": hashes, "length": path.length,
                               "profile": asdict(profile), "world_sha256": world_hash,
                               "registered_site": asdict(site),
                               **({"mixed_mission": path.metadata()} if isinstance(path, MixedPlan) else {}),
                               "dt": DT, "mode": args.mode, "fault": args.inject_fault, "executor": args.executor,
                               "horizontal_authority": asdict(authority),
                               "effective_horizontal_accel": authority.effective(G_ACCEL),
                               "experimental_speed": args.experimental_speed,
                               **({"tangent_yaw_feedforward": args.tangent_yaw_feedforward}
                                  if profile.heading.type == "path_tangent" else {}),
                               **({"reference_slew_mps2": DEFAULT_REFERENCE_SLEW if slew is None else slew}
                                  if args.executor == "velocity" else {}),
                               **({"experimental_headroom": True,
                                   "reference_ceiling_mps": profile.speed.max_mps,
                                   "ground_speed_guard_mps": overspeed_limit(profile.speed.target_mps),
                                   "ground_speed_guard_duration_s": OVERSPEED_DURATION_S}
                                  if args.experimental_headroom else {})}
            metadata.update(payload)
            if on_preflight is not None:
                on_preflight(dict(metadata, environment=str(environment)), path)
            if dry_run:
                if on_preflight is None:
                    print(json.dumps(metadata, indent=2, allow_nan=False))
                return 0
            log = args.log.resolve()
            log.parent.mkdir(parents=True, exist_ok=True)
            if args.images:
                args.images.mkdir(parents=True, exist_ok=True)
            if payload.get("sensors", {}).get("image_directory"):
                Path(payload["sensors"]["image_directory"]).mkdir()
            spec = {**payload, "log": str(log), "fault": args.inject_fault,
                    "environment": str(environment),
                    "executor": args.executor, "authority": args.authority,
                    "altitude_diagnostics": args.altitude_diagnostics,
                    "horizontal_authority": asdict(authority), "experimental_speed": args.experimental_speed,
                    "experimental_headroom": args.experimental_headroom,
                    "reference_slew_mps2": slew,
                    "tangent_yaw_feedforward": args.tangent_yaw_feedforward,
                    "captures": [round(time / DT) for time in args.capture_at],
                    "images": str(args.images.resolve()) if args.images else None}
            (directory / "spec.json").write_text(json.dumps(spec))
            with log.open("w", encoding="utf-8") as stream:
                write(stream, metadata)
            env = dict(os.environ, MC_A4A_DIR=temporary, WEBOT_DRIVER_LOG_DIR=temporary,
                       PYTHONDONTWRITEBYTECODE="1")
            if payload or full_flight:
                env["MC_SLAM_PAYLOAD"] = "1"
            else:
                env.pop("MC_SLAM_PAYLOAD", None)
            env["PYTHONPATH"] = os.pathsep.join(filter(None, (str(PROJECT), env.get("PYTHONPATH"))))
            cmd = [args.webots, "--batch", "--stdout", "--stderr", f"--mode={args.mode}"]
            if not args.render:
                cmd += ["--no-rendering"]

            def cancel(_signal, _frame):
                (directory / "cancel").touch()

            previous = {sig: signal.signal(sig, cancel) for sig in (signal.SIGINT, signal.SIGTERM)}
            try:
                status = subprocess.run([*cmd, str(world)], env=env, start_new_session=True).returncode
            finally:
                for sig, handler in previous.items():
                    signal.signal(sig, handler)
            if not (directory / "result").exists():
                terminal = {"record": "terminal", "status": "failed", "cause": f"Webots exited ({status})"}
                with log.open("a", encoding="utf-8") as stream:
                    write(stream, terminal)
                if on_terminal is not None:
                    on_terminal(terminal)
                return 1
            terminal = json.loads((directory / "result").read_text())
            if terminal["cause"] == "native controller heartbeat expired":
                with log.open("a", encoding="utf-8") as stream:
                    write(stream, terminal)
            if on_terminal is not None:
                on_terminal(terminal)
            return EXIT[terminal["status"]]
    except (TypeError, ValueError, OSError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    raise SystemExit(main())
