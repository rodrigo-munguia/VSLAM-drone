#!/usr/bin/env python3
"""Eval-only adapters for Plot2 during bag replay.

Forwards camera images and ground-truth odometry into Plot2 subscriptions.
GT positions are transformed into the LocalSLAM public odom frame using the
same fixed reference policy as post_run_analysis (Webots-identical math).
"""
from __future__ import annotations

import argparse
import sys
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from interfaces.msg import EstimatorReference, Frame
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

from vslam_replay.gt_reference_transform import (
    GtReferenceTransform,
    resolve_from_estimator_reference,
    resolve_paired_odom_fallback,
    transform_gt_trajectory,
)


class PlotEvalBridge(Node):
    def __init__(
        self,
        image_topic: str,
        gt_odom_topic: str | None,
        dest_frame: str,
        estimation_start_s: float | None,
    ) -> None:
        super().__init__("vslam_replay_plot_bridge")
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self._dest_frame = dest_frame
        self._estimation_start_s = estimation_start_s
        self._pub_frame = self.create_publisher(Frame, "/vslam_replay/plot_frame", 10)
        self._pub_gt = self.create_publisher(PointStamped, "/vslam_replay/plot_gt", 10)
        self._gt_buffer: deque[tuple[float, Odometry]] = deque(maxlen=50000)
        self._est_buffer: list[list[float]] = []
        self._ref_msgs: list[dict] = []
        self._session_ref: GtReferenceTransform | None = None
        self._lslam_plot_active = False
        self._pending_gt_flush = False
        self.create_subscription(Image, image_topic, self._on_image, 10)
        if gt_odom_topic:
            self.create_subscription(Odometry, gt_odom_topic, self._on_gt, 10)
        self.create_subscription(
            EstimatorReference,
            "/EKFslam/estimator_reference",
            self._on_estimator_reference,
            10,
        )
        self.create_subscription(Odometry, "/EKFslam/odometry", self._on_est_odom, 10)
        self.get_logger().info(
            "Plot eval bridge image=%s gt_odom=%s dest_frame=%s"
            % (image_topic, gt_odom_topic or "none", dest_frame)
        )

    def _stamp_sec(self, msg) -> float:
        s = msg.header.stamp
        return float(s.sec) + 1e-9 * float(s.nanosec)

    @staticmethod
    def _ref_dict(msg: EstimatorReference) -> dict:
        return {
            "valid": bool(msg.valid),
            "epoch_id": int(msg.epoch_id),
            "heading_valid": bool(msg.heading_valid),
            "heading_stamp": {
                "sec": int(msg.heading_stamp.sec),
                "nanosec": int(msg.heading_stamp.nanosec),
            },
            "yaw_enu_equivalent": float(msg.yaw_enu_equivalent),
            "altitude_update_enabled": bool(msg.altitude_update_enabled),
            "altitude_valid": bool(msg.altitude_valid),
            "altitude_stamp": {
                "sec": int(msg.altitude_stamp.sec),
                "nanosec": int(msg.altitude_stamp.nanosec),
            },
            "robot_init_x": float(msg.robot_init_x),
            "robot_init_y": float(msg.robot_init_y),
            "robot_init_z": float(msg.robot_init_z),
        }

    def _on_est_odom(self, msg: Odometry) -> None:
        t = self._stamp_sec(msg)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._est_buffer.append([t, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        if not self._lslam_plot_active:
            self._lslam_plot_active = True
            if self._pending_gt_flush:
                self._flush_gt_buffer()

    def _on_estimator_reference(self, msg: EstimatorReference) -> None:
        self._ref_msgs.append(self._ref_dict(msg))
        if msg.valid:
            self._try_resolve_reference()

    def _build_gt_traj(self) -> np.ndarray:
        rows = []
        for _t, odom in self._gt_buffer:
            p = odom.pose.pose.position
            q = odom.pose.pose.orientation
            rows.append([_t, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        return np.asarray(rows, dtype=np.float64) if rows else np.zeros((0, 8))

    def _build_est_traj(self) -> np.ndarray:
        if not self._est_buffer:
            return np.zeros((0, 8))
        return np.asarray(self._est_buffer, dtype=np.float64)

    def _try_resolve_reference(self) -> None:
        if self._session_ref is not None and self._session_ref.valid:
            return
        gt_traj = self._build_gt_traj()
        est_traj = self._build_est_traj()
        if len(gt_traj) == 0 or len(est_traj) == 0:
            return
        ref = None
        valid_refs = [r for r in self._ref_msgs if r.get("valid")]
        if valid_refs:
            ref = resolve_from_estimator_reference(valid_refs[-1], gt_traj, est_traj)
        if ref is None or not ref.valid:
            ref = resolve_paired_odom_fallback(gt_traj, est_traj)
        if not ref.valid:
            self.get_logger().warn("GT reference unresolved: %s" % ref.failure_reason)
            return
        self._session_ref = ref
        self.get_logger().info(
            "GT reference resolved method=%s yaw_enu=%.4f origin=(%.3f,%.3f,%.3f)"
            % (ref.method, ref.yaw_enu, ref.origin_x, ref.origin_y, ref.origin_z)
        )
        if self._lslam_plot_active:
            self._flush_gt_buffer()
        else:
            self._pending_gt_flush = True

    def _publish_gt_point(self, t: float, x: float, y: float, z: float) -> None:
        p = PointStamped()
        p.header.stamp.sec = int(t)
        p.header.stamp.nanosec = int(round((t - int(t)) * 1e9))
        p.header.frame_id = self._dest_frame
        p.point.x = x
        p.point.y = y
        p.point.z = z
        self._pub_gt.publish(p)

    def _flush_gt_buffer(self) -> None:
        if self._session_ref is None or not self._session_ref.valid:
            return
        gt_traj = self._build_gt_traj()
        if len(gt_traj) == 0:
            return
        aligned = transform_gt_trajectory(gt_traj, self._session_ref)
        for row in aligned:
            self._publish_gt_point(float(row[0]), float(row[1]), float(row[2]), float(row[3]))

    def _on_gt(self, msg: Odometry) -> None:
        t = self._stamp_sec(msg)
        self._gt_buffer.append((t, msg))
        if self._session_ref is None or not self._session_ref.valid:
            if len(self._est_buffer) > 0:
                self._try_resolve_reference()
            return
        if not self._lslam_plot_active:
            return
        p = msg.pose.pose.position
        x, y, z = self._session_ref.transform_position(p.x, p.y, p.z)
        self._publish_gt_point(t, x, y, z)

    def _on_image(self, msg: Image) -> None:
        out = Frame()
        out.img = msg
        out.range = 0.0
        out.time = int(msg.header.stamp.sec) * 1000 + int(msg.header.stamp.nanosec) // 1_000_000
        self._pub_frame.publish(out)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--image-topic", required=True)
    parser.add_argument("--gt-odom-topic", default="")
    parser.add_argument("--dest-frame", default="odom")
    parser.add_argument("--estimation-start-s", type=float, default=None)
    args, _unknown = parser.parse_known_args()
    rclpy.init()
    node = PlotEvalBridge(
        args.image_topic,
        args.gt_odom_topic or None,
        args.dest_frame,
        args.estimation_start_s,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())