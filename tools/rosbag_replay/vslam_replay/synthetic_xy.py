"""Opt-in ideal XY observations from committed payload truth."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

EVALUATION_TOPIC = "/vslam_replay/truth/ahrs_odom"
AIDING_TOPIC = "/vslam_replay/synthetic_xy"


class FirstPosePerBin:
    """Select the first available acquisition in each 100 ms bin, causally."""

    def __init__(self, cutoff_ns):
        self.cutoff_ns = cutoff_ns
        self.last_bin = -1

    def accept(self, stamp_ns):
        sample_bin = stamp_ns // 100_000_000
        if 0 < stamp_ns < self.cutoff_ns and sample_bin > self.last_bin:
            self.last_bin = sample_bin
            return True
        return False


def point_from_pose(header, position):
    from geometry_msgs.msg import PointStamped

    point = PointStamped()
    point.header = header
    point.point.x, point.point.y = position.x, position.y
    return point


def synthetic_xy_enabled(raw):
    replay = raw.get("replay") or {}
    return (replay.get("synthetic_initialization_xy") is True
            or replay.get("synthetic_mode2_xy") is True)


def native_inputs(package, cfg):
    from vslam_replay.dataset_v1 import DatasetV1Error, extrinsics_from_v1_camera

    estimator = cfg.raw["estimator"]
    mode = estimator.get("initialization_mode")
    if mode not in ("historical_attitude", "navigation_aided"):
        raise DatasetV1Error("synthetic initialization XY requires historical_attitude or navigation_aided")
    ids = cfg.raw["native_dataset"]["sensor_ids"]
    manifest = package.manifest
    calib = package.calibration["sensors"]
    body = manifest["frames"]["body"]
    sensors = {sensor["id"]: sensor for sensor in manifest["sensors"]}
    world = manifest["frames"]["world"]
    try:
        ahrs = calib[ids["imu_attitude"]]
        camera = calib[ids["monocular_camera"]]
        ahrs_tf = ahrs["T_parent_child"]
        camera_tf = camera["T_parent_child"]
        offset = tuple(map(float, ahrs_tf["translation_m"]))
        if (
            manifest["frames"]["convention"] != {"body": "flu", "world": "enu", "camera_optical": "ros_optical"}
            or ahrs.get("orientation_convention") != "enu_flu"
            or sensors[ids["imu_attitude"]]["parent_frame"] != body or camera["parent_frame"] != body
            or ahrs_tf["rotation_xyzw"] != [0, 0, 0, 1]
            or len(offset) != 3 or not all(map(math.isfinite, offset))
        ):
            raise ValueError("expected calibrated body-aligned FLU AHRS and ENU truth")
        events = package.events["events"]
        interval = estimator["lifecycle"]["estimation_interval_id"]
        start = next(e["time_ns"] for e in events
                     if e["type"] == "estimation_start" and e.get("interval_id", 0) == interval)
        cutoff = start
        if mode == "navigation_aided":
            cutoff = next(e["time_ns"] for e in events if e["type"] == "x_scoring_start")
            if cutoff - start != 3_000_000_000:
                raise ValueError("scoring start must match the production three-second aiding cutoff")
        extrinsics = extrinsics_from_v1_camera({
            "T_parent_child": {
                **camera_tf,
                "translation_m": [c - a for c, a in zip(camera_tf["translation_m"], offset)],
            },
        })
    except (KeyError, TypeError, ValueError, StopIteration) as exc:
        raise DatasetV1Error(f"synthetic initialization XY: {exc}") from exc
    return body, world, offset, cutoff, extrinsics


def main():
    import numpy as np
    import rclpy
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PointStamped

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--truth-topic", required=True)
    parser.add_argument("--body", required=True)
    parser.add_argument("--world", required=True)
    parser.add_argument("--offset", nargs=3, type=float, required=True)
    parser.add_argument("--cutoff-ns", type=int, required=True)
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("vslam_replay_synthetic_xy")
    evaluation = node.create_publisher(Odometry, EVALUATION_TOPIC, 50)
    aiding = node.create_publisher(PointStamped, AIDING_TOPIC, 10)
    selection = FirstPosePerBin(args.cutoff_ns)
    offset = np.array(args.offset)
    failure = None
    with args.log.open("w", buffering=1) as log:
        def on_truth(msg):
            nonlocal failure
            if (msg.header.frame_id, msg.child_frame_id) != (args.world, args.body):
                failure = ValueError("unexpected frames in recorded physical odometry")
                return
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            qv = np.array((q.x, q.y, q.z))
            t = 2 * np.cross(qv, offset)
            delta = offset + q.w * t + np.cross(qv, t)
            p.x, p.y, p.z = np.array((p.x, p.y, p.z)) + delta
            v, omega = msg.twist.twist.linear, msg.twist.twist.angular
            v.x, v.y, v.z = np.array((v.x, v.y, v.z)) + np.cross((omega.x, omega.y, omega.z), offset)
            msg.child_frame_id = "payload_ahrs"
            evaluation.publish(msg)
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if selection.accept(stamp):
                aiding.publish(point_from_pose(msg.header, p))
                log.write(json.dumps({"stamp_ns": stamp, "xy": [p.x, p.y]}) + "\n")

        node.create_subscription(Odometry, args.truth_topic, on_truth, 50)
        try:
            while rclpy.ok() and failure is None:
                rclpy.spin_once(node, timeout_sec=0.2)
            if failure is not None:
                raise failure
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
