#!/usr/bin/env python3
"""Lightweight trajectory recorder for replay runs (evaluation-only GT)."""
from __future__ import annotations

import argparse
import csv
import json
import signal
import time
import sys
import threading
from dataclasses import asdict, dataclass
from pathlib import Path

import rclpy
from interfaces.msg import EstimatorReference, Lslam
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


def _stamp_sec(msg) -> float:
    s = msg.header.stamp
    return float(s.sec) + 1e-9 * float(s.nanosec)


def _cloud_point_count(msg: PointCloud2) -> int:
    if msg.height > 1:
        return int(msg.width) * int(msg.height)
    return int(msg.width)


@dataclass
class LandmarkObservability:
    messages: int = 0
    empty_clouds: int = 0
    nonempty_clouds: int = 0
    max_points: int = 0
    first_nonempty_stamp_s: float | None = None
    tracked_2d_features_max: int = 0
    lslam_messages: int = 0

    def to_dict(self) -> dict:
        return asdict(self)


class ReplayRecorder(Node):
    def __init__(
        self,
        out_dir: Path,
        gt_topic: str | None,
        eval_start_s: float | None,
        eval_stop_s: float | None,
    ):
        super().__init__("vslam_replay_recorder")
        self.set_parameters(
            [rclpy.parameter.Parameter("use_sim_time", rclpy.parameter.Parameter.Type.BOOL, True)]
        )
        self.out_dir = out_dir
        out_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._lslam_path = out_dir / "localslam_odom.csv"
        self._gt_path = out_dir / "ground_truth_odom.csv"
        self._events_path = out_dir / "lifecycle_events.csv"
        self._landmark_stats_path = out_dir / "landmark_observability.json"
        self._eval_start_s = eval_start_s
        self._eval_stop_s = eval_stop_s
        self._est_ref_path = out_dir / "estimator_reference_messages.json"
        self._est_ref_messages: list[dict] = []
        self._lslam = open(self._lslam_path, "w", newline="", encoding="utf-8")
        self._gt = open(self._gt_path, "w", newline="", encoding="utf-8")
        self._ev = open(self._events_path, "w", newline="", encoding="utf-8")
        self._lw = csv.writer(self._lslam)
        self._gw = csv.writer(self._gt)
        self._ew = csv.writer(self._ev)
        self._lw.writerow(["t", "x", "y", "z", "qx", "qy", "qz", "qw"])
        self._gw.writerow(["t", "x", "y", "z", "qx", "qy", "qz", "qw"])
        self._ew.writerow(["wall_t", "event"])
        self._landmarks = LandmarkObservability()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=200,
        )
        qos_rel = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=200,
        )
        self.create_subscription(Odometry, "/EKFslam/odometry", self._on_lslam, qos)
        self.create_subscription(
            EstimatorReference,
            "/EKFslam/estimator_reference",
            self._on_estimator_reference,
            qos_rel,
        )
        if gt_topic:
            self.create_subscription(Odometry, gt_topic, self._on_gt, qos_rel)
        self.create_subscription(PointCloud2, "/EKFslam/landmarks", self._on_landmarks, qos)
        self.create_subscription(Lslam, "/lslam_data_topic", self._on_lslam_data, qos)
        if eval_start_s is not None and eval_stop_s is not None:
            (out_dir / "evaluation_window.json").write_text(
                json.dumps(
                    {
                        "start_acq_s": eval_start_s,
                        "stop_acq_s": eval_stop_s,
                        "alignment": "odom_header_stamp_acquisition_seconds",
                        "note": "Full GT/odom CSV retained; ATE uses this window only",
                    },
                    indent=2,
                ),
                encoding="utf-8",
            )
        self.log_event("recorder_started")

    def log_event(self, name: str) -> None:
        import time

        with self._lock:
            self._ew.writerow([time.time(), name])
            self._ev.flush()

    def _write_odom(self, writer, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        writer.writerow([_stamp_sec(msg), p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def _on_lslam(self, msg: Odometry) -> None:
        with self._lock:
            self._write_odom(self._lw, msg)
            self._lslam.flush()

    def _on_gt(self, msg: Odometry) -> None:
        with self._lock:
            self._write_odom(self._gw, msg)
            self._gt.flush()

    @staticmethod
    def _estimator_reference_to_dict(msg: EstimatorReference) -> dict:
        return {
            "valid": bool(msg.valid),
            "epoch_id": int(msg.epoch_id),
            "heading_valid": bool(msg.heading_valid),
            "heading_stamp": {
                "sec": int(msg.heading_stamp.sec),
                "nanosec": int(msg.heading_stamp.nanosec),
            },
            "yaw_at_home_internal": float(msg.yaw_at_home_internal),
            "yaw_enu_equivalent": float(msg.yaw_enu_equivalent),
            "altitude_update_enabled": bool(msg.altitude_update_enabled),
            "altitude_valid": bool(msg.altitude_valid),
            "altitude_stamp": {
                "sec": int(msg.altitude_stamp.sec),
                "nanosec": int(msg.altitude_stamp.nanosec),
            },
            "altitude_home_up": float(msg.altitude_home_up),
            "robot_init_x": float(msg.robot_init_x),
            "robot_init_y": float(msg.robot_init_y),
            "robot_init_z": float(msg.robot_init_z),
            "header_frame_id": str(msg.header.frame_id),
            "recorded_wall_t": time.time(),
        }

    def _on_estimator_reference(self, msg: EstimatorReference) -> None:
        with self._lock:
            self._est_ref_messages.append(self._estimator_reference_to_dict(msg))
            self._est_ref_path.write_text(
                json.dumps({"messages": self._est_ref_messages}, indent=2),
                encoding="utf-8",
            )

    def _on_landmarks(self, msg: PointCloud2) -> None:
        n = _cloud_point_count(msg)
        t = _stamp_sec(msg)
        with self._lock:
            self._landmarks.messages += 1
            if n == 0:
                self._landmarks.empty_clouds += 1
            else:
                self._landmarks.nonempty_clouds += 1
                self._landmarks.max_points = max(self._landmarks.max_points, n)
                if self._landmarks.first_nonempty_stamp_s is None:
                    self._landmarks.first_nonempty_stamp_s = t

    def _on_lslam_data(self, msg: Lslam) -> None:
        tracked = len(msg.matched_img_feats) + len(msg.unmatched_img_feats)
        tracked += len(msg.matched_img_anchors) + len(msg.unmatched_img_anchors)
        with self._lock:
            self._landmarks.lslam_messages += 1
            self._landmarks.tracked_2d_features_max = max(
                self._landmarks.tracked_2d_features_max, tracked
            )

    def close(self) -> None:
        with self._lock:
            self._lslam.close()
            self._gt.close()
            self._ev.close()
            self._landmark_stats_path.write_text(
                json.dumps(self._landmarks.to_dict(), indent=2), encoding="utf-8"
            )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--gt-topic", default="")
    parser.add_argument("--eval-start-s", type=float, default=None)
    parser.add_argument("--eval-stop-s", type=float, default=None)
    args = parser.parse_args()
    rclpy.init()
    node = ReplayRecorder(
        args.output_dir,
        args.gt_topic or None,
        args.eval_start_s,
        args.eval_stop_s,
    )
    stop = {"done": False}

    def _stop(*_a):
        stop["done"] = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    try:
        while rclpy.ok() and not stop["done"]:
            rclpy.spin_once(node, timeout_sec=0.25)
    finally:
        node.log_event("recorder_stopping")
        node.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())