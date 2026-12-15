"""Nonphysical Webots scene attachment and committed pose verification for A4c."""

from dataclasses import asdict
from math import atan2, dist, hypot, isfinite

from .mission_result_adapters import quaternion
from .slam_payload import AircraftPose, FORWARD, OPTICAL_FORWARD, Pose, rotate, rotation_distance

POSE_LIMIT = 1e-5
TIME_LIMIT = 1e-8
NODES = {"pivot": "PAYLOAD_MOUNT", "payload": "SLAM_PAYLOAD", "ahrs": "SLAM_AHRS",
         "camera": "SLAM_CAMERA_OPTICAL", "laser": "SLAM_LASER"}


def axis_angle(q):
    """Convert canonical active XYZW to the Webots axis and angle field."""
    length = hypot(*q[:3])
    if length == 0:
        return (0.0, 0.0, 1.0, 0.0)
    return (*(x / length for x in q[:3]), 2 * atan2(length, q[3]))


def _numbers(values):
    return " ".join(format(x, ".17g") for x in values)


def _scene_pose(name, pose, children="", *, rotation_field=None):
    rotation = f"IS {rotation_field}" if rotation_field else _numbers(axis_angle(pose.quaternion_xyzw))
    return (f"DEF {name} Pose {{\n"
            f"  translation {_numbers(pose.position_m)}\n"
            f"  rotation {rotation}\n"
            f"  children [\n{children}\n  ]\n}}")


def payload_scene(config, devices=None, *, exposed_rotation=True, initial_rotation=(0, 0, 0, 1)):
    """Build one hierarchy of reusable reference poses and small inspection glyphs."""
    assembly = config.assembly
    camera_glyph = """
    Shape {
      appearance PBRAppearance { baseColor 1 0.8 0.05 emissiveColor 0.35 0.2 0 }
      geometry Sphere { radius 0.027 }
    }
    Pose {
      translation 0 0 0.115
      rotation 1 0 0 1.5707963267948966
      children [
        Shape {
          appearance PBRAppearance { baseColor 1 0.8 0.05 emissiveColor 0.35 0.2 0 }
          geometry Cylinder { height 0.23 radius 0.012 }
        }
      ]
    }"""
    marker = """
    Shape {
      appearance PBRAppearance { baseColor 0.03 0.8 0.9 emissiveColor 0 0.24 0.3 }
      geometry Box { size 0.19 0.19 0.06 }
    }"""
    if devices is not None:
        marker = ""
    sensors = "\n".join(_scene_pose(NODES[name], getattr(assembly, name),
                                   devices.get(name, "") if devices is not None else
                                   camera_glyph if name == "camera" else "")
                        for name in ("ahrs", "camera", "laser"))
    payload = _scene_pose(NODES["payload"], Pose(config.mount.payload_offset_m), marker + sensors)
    adjustable = _scene_pose("SLAM_ADJUSTABLE", Pose(quaternion_xyzw=initial_rotation), payload, rotation_field="slamMountRotation" if exposed_rotation else None)
    return _scene_pose(NODES["pivot"], config.mount.pivot, adjustable)


def aircraft_sample(snapshot):
    matrix = [component for row in snapshot.orientation for component in row]
    return AircraftPose(snapshot.state.time_s, Pose(snapshot.state.position, quaternion(matrix)))


def pose_error(actual, expected):
    return {"position_m": dist(actual.position_m, expected.position_m),
            "rotation_rad": rotation_distance(actual.quaternion_xyzw, expected.quaternion_xyzw)}


class WebotsPayload:
    """Reference handles only. The aircraft controller owns stepping and commits."""

    def __init__(self, robot, *, slot=False):
        lookup = robot.getFromDef if slot else robot.getFromProtoDef
        self.nodes = {name: lookup(def_name) for name, def_name in NODES.items()}
        adjustable = lookup("SLAM_ADJUSTABLE")
        if any(node is None for node in self.nodes.values()) or adjustable is None:
            raise RuntimeError("payload reference hierarchy is missing from the staged aircraft")
        self.rotation = adjustable.getField("rotation") if slot else robot.getField("slamMountRotation")
        if self.rotation is None:
            raise RuntimeError("payload adjustable rotation is missing")

    def queue(self, state):
        self.rotation.setSFRotation(list(axis_angle(state.snapshot.relative_quaternion_xyzw)))

    def read(self, state, aircraft_row):
        expected = state.snapshot
        try:
            actual = {name: Pose(node.getPosition(), quaternion(node.getOrientation()))
                      for name, node in self.nodes.items()}
            time = aircraft_row["webots_time_s"]
            body = Pose(aircraft_row["webots_position"], quaternion(aircraft_row["webots_orientation"]))
            origin = body.inverse().compose(actual["pivot"])
            relative = actual["pivot"].inverse().compose(actual["payload"])
            ahrs_to_camera = actual["ahrs"].inverse().compose(actual["camera"])
            camera_to_laser = actual["camera"].inverse().compose(actual["laser"])
            beam = rotate(actual["laser"].quaternion_xyzw, FORWARD)
            optical = rotate(actual["camera"].quaternion_xyzw, OPTICAL_FORWARD)
            config = state.config
            assembly = config.assembly
            errors = {name: pose_error(value, getattr(expected, name)) for name, value in actual.items()}
            errors.update(pivot_attachment=pose_error(origin, config.mount.pivot),
                          relative_mount=pose_error(relative, expected.pivot.inverse().compose(expected.payload)),
                          ahrs_to_camera=pose_error(ahrs_to_camera, assembly.ahrs.inverse().compose(assembly.camera)),
                          camera_to_laser=pose_error(camera_to_laser, assembly.camera.inverse().compose(assembly.laser)))
            beam_error = dist(beam, expected.beam_direction_enu)
            time_error = abs(time - expected.aircraft.time_s)
            if (not isfinite(time_error) or time_error > TIME_LIMIT or beam_error > POSE_LIMIT
                    or any(max(error.values()) > POSE_LIMIT for error in errors.values())
                    or assembly.range_initializer_compatible and dist(beam, optical) > POSE_LIMIT):
                raise ValueError(f"pose/time residual exceeds tolerance: {errors}, beam={beam_error}, time={time_error}")
        except (ValueError, TypeError, OverflowError) as error:
            raise RuntimeError(f"payload read-back consistency failure at tick {aircraft_row['tick']}: {error}") from error

        return {"simulation_time_s": time, "aircraft_tick": aircraft_row["tick"],
                "actual": {name: asdict(pose) for name, pose in actual.items()},
                "beam_direction_enu": beam, "expected_payload": asdict(expected.payload),
                "commanded_mount_axis_angle": axis_angle(expected.relative_quaternion_xyzw),
                "actual_relative_quaternion_xyzw": relative.quaternion_xyzw,
                "desired_quaternion_xyzw": expected.desired_quaternion_xyzw,
                "relative_travel_rad": expected.relative_travel_rad,
                "relative_rate_rad_s": expected.relative_rate_rad_s,
                "target_error_rad": expected.target_error_rad,
                "travel_limited": expected.travel_limited, "rate_limited": expected.rate_limited,
                "heading_projection_unavailable": expected.heading_projection_unavailable,
                "pose_errors": errors, "beam_error": beam_error, "time_error_s": time_error}
