#!/usr/bin/env python3
"""VMT benchmark visualization / evaluation overlays (VMT-IMPL-A8a3).

Publishes GT markers, estimate–GT errors, and UAV/reference trajectories.
Does not participate in detection, PnP, EKF, or control.
"""

from __future__ import annotations

import argparse
import math
from collections import deque
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, Header
from visualization_msgs.msg import Marker, MarkerArray
from vision_msgs.msg import Detection3DArray

from webot_package.mission_contract import load_mission
from webot_package.mission_geometry import compile_mission
from webot_package.vmt_benchmark_catalog import (
    load_catalog,
    parse_marker_id,
    physical_orientation_error_rad,
    quat_wxyz_to_xyzw,
    require_side_length,
    resolve_markers_gt_path,
    rotation_matrix,
    square_corners_enu,
)

TRANSIENT = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
)
RELIABLE = QoSProfile(
    depth=10,
    durability=DurabilityPolicy.VOLATILE,
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
)


def _color(r, g, b, a=1.0) -> ColorRGBA:
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def _point(x, y, z) -> Point:
    return Point(x=float(x), y=float(y), z=float(z))


# Estimate namespaces forwarded for independently selectable RViz layers.
_NS_ESTIMATE = frozenset({"vmt_outline", "vmt_axes", "vmt_text"})
_NS_COV = frozenset({"vmt_cov"})
_NS_ORI = frozenset({"vmt_ori_unc"})


class VmtBenchmarkViz(Node):
    def __init__(self, *, catalog_path: Path | None, mission_path: Path | None,
                 configured_side_length_m: float, frame_id: str,
                 path_max_poses: int):
        super().__init__("vmt_benchmark_viz")
        self.frame_id = frame_id
        self.path_max = int(path_max_poses)
        catalog_file = catalog_path or resolve_markers_gt_path()
        self.catalog = load_catalog(catalog_file)
        self.side_length_m = require_side_length(
            self.catalog, configured_side_length_m)
        self.markers_by_id = {int(m["id"]): m for m in self.catalog["markers"]}
        self.get_logger().info(
            f"loaded catalog {catalog_file} L={self.side_length_m} m "
            f"ids={sorted(self.markers_by_id)}")

        self.pub_gt = self.create_publisher(
            MarkerArray, "/vmt_benchmark/ground_truth", TRANSIENT)
        self.pub_err = self.create_publisher(
            MarkerArray, "/vmt_benchmark/errors", RELIABLE)
        self.pub_ref = self.create_publisher(
            PathMsg, "/vmt_benchmark/reference_path", TRANSIENT)
        self.pub_truth = self.create_publisher(
            PathMsg, "/vmt_benchmark/truth_path", RELIABLE)
        self.pub_nav = self.create_publisher(
            PathMsg, "/vmt_benchmark/navigation_path", RELIABLE)
        # Split /vmt/markers namespaces so RViz layers are independently selectable.
        self.pub_est = self.create_publisher(
            MarkerArray, "/vmt_benchmark/estimated_markers", RELIABLE)
        self.pub_cov = self.create_publisher(
            MarkerArray, "/vmt_benchmark/position_covariance", RELIABLE)
        self.pub_ori = self.create_publisher(
            MarkerArray, "/vmt_benchmark/orientation_uncertainty", RELIABLE)

        self.truth_path = PathMsg()
        self.truth_path.header.frame_id = frame_id
        self.nav_path = PathMsg()
        self.nav_path.header.frame_id = frame_id
        self._truth_pts: deque[PoseStamped] = deque(maxlen=self.path_max)
        self._nav_pts: deque[PoseStamped] = deque(maxlen=self.path_max)
        self._nav_xy = None
        self._nav_z = None
        self._unmatched: set[str] = set()

        self._publish_ground_truth()
        if mission_path is not None:
            self._publish_reference(mission_path)
        else:
            self.get_logger().warn("no mission path; reference_path empty")

        self.create_subscription(
            Detection3DArray, "/vmt/detections", self._on_detections, RELIABLE)
        self.create_subscription(
            MarkerArray, "/vmt/markers", self._on_vmt_markers, RELIABLE)
        # Aircraft ground-truth pose from payload bridge (ENU ≡ odom origin).
        self.create_subscription(
            PoseStamped, "/payload/truth/aircraft/pose", self._on_truth, RELIABLE)
        from geometry_msgs.msg import PointStamped
        self.create_subscription(
            PointStamped, "/payload/external_position_xy", self._on_nav_xy, RELIABLE)
        self.create_subscription(
            PointStamped, "/payload/navigation_altitude", self._on_nav_z, RELIABLE)

        # Re-latch GT periodically so late RViz joiners see markers.
        self.create_timer(2.0, self._publish_ground_truth)

    def _header(self, stamp=None) -> Header:
        h = Header()
        h.frame_id = self.frame_id
        h.stamp = stamp if stamp is not None else self.get_clock().now().to_msg()
        return h

    def _publish_ground_truth(self) -> None:
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        header = self._header(stamp)
        green = _color(0.05, 0.9, 0.2)
        for mid, marker in self.markers_by_id.items():
            corners = square_corners_enu(marker, self.side_length_m)
            outline = Marker()
            outline.header = header
            outline.ns = "gt_outline"
            outline.id = mid
            outline.type = Marker.LINE_STRIP
            outline.action = Marker.ADD
            outline.scale.x = 0.04
            outline.color = green
            outline.pose.orientation.w = 1.0
            for c in corners:
                outline.points.append(_point(*c))
            outline.points.append(_point(*corners[0]))
            arr.markers.append(outline)

            R = rotation_matrix(marker)
            p = np.array(marker["position_enu_m"], float)
            axis_len = 0.5 * self.side_length_m
            axes = Marker()
            axes.header = header
            axes.ns = "gt_axes"
            axes.id = mid
            axes.type = Marker.LINE_LIST
            axes.action = Marker.ADD
            axes.scale.x = 0.02
            axes.pose.orientation.w = 1.0
            for col, rgb in enumerate(((1, 0, 0), (0, 1, 0), (0, 0, 1))):
                d = R[:, col] * axis_len
                axes.points.append(_point(*p))
                axes.points.append(_point(*(p + d)))
                axes.colors.append(_color(*rgb))
                axes.colors.append(_color(*rgb))
            arr.markers.append(axes)

            centre = Marker()
            centre.header = header
            centre.ns = "gt_centre"
            centre.id = mid
            centre.type = Marker.SPHERE
            centre.action = Marker.ADD
            centre.scale.x = centre.scale.y = centre.scale.z = 0.08
            centre.color = green
            centre.pose.position = _point(*p)
            q = quat_wxyz_to_xyzw(marker["quaternion_wxyz"])
            centre.pose.orientation.x, centre.pose.orientation.y = q[0], q[1]
            centre.pose.orientation.z, centre.pose.orientation.w = q[2], q[3]
            arr.markers.append(centre)

            text = Marker()
            text.header = header
            text.ns = "gt_text"
            text.id = mid
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.scale.z = 0.25
            text.color = green
            text.pose.position = _point(p[0], p[1], p[2] + 0.2 * self.side_length_m)
            text.pose.orientation.w = 1.0
            text.text = f"GT {mid}"
            arr.markers.append(text)
        self.pub_gt.publish(arr)

    def _publish_reference(self, mission_path: Path) -> None:
        mission = load_mission(mission_path)
        compiled = compile_mission(mission)
        path = PathMsg()
        path.header = self._header()
        # Prefer compiled Path.evaluate samples (actual mission geometry).
        samples: list[tuple[float, float, float]] = []
        for entry in getattr(compiled, "entries", []) or []:
            if hasattr(entry, "evaluate") and hasattr(entry, "length"):
                length = float(entry.length)
                if length <= 0.0:
                    continue
                step = 1.0
                n = max(2, int(math.ceil(length / step)) + 1)
                for i in range(n):
                    s = (i / (n - 1)) * length
                    sample = entry.evaluate(s)
                    pos = getattr(sample, "position", sample)
                    samples.append((float(pos[0]), float(pos[1]), float(pos[2])))
                continue
            # Vertical takeoff / land: start → end.
            if hasattr(entry, "start") and hasattr(entry, "end"):
                a, b = entry.start, entry.end
                samples.append((float(a[0]), float(a[1]), float(a[2])))
                samples.append((float(b[0]), float(b[1]), float(b[2])))
        for xyz in samples:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position = _point(*xyz)
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.pub_ref.publish(path)
        self.get_logger().info(f"reference_path poses={len(path.poses)}")

    def _on_truth(self, msg: PoseStamped) -> None:
        ps = PoseStamped()
        # Numerically ENU world; republish under configured map frame (odom).
        ps.header = self._header(msg.header.stamp)
        ps.pose = msg.pose
        self._truth_pts.append(ps)
        self.truth_path.header = ps.header
        self.truth_path.poses = list(self._truth_pts)
        self.pub_truth.publish(self.truth_path)

    def _on_nav_xy(self, msg) -> None:
        self._nav_xy = (msg.point.x, msg.point.y, msg.header.stamp)

    def _on_nav_z(self, msg) -> None:
        self._nav_z = (msg.point.z, msg.header.stamp)
        if self._nav_xy is None:
            return
        # Exact-stamp composition when stamps match; else use latest pair.
        sx, sy, stamp_xy = self._nav_xy
        sz, stamp_z = self._nav_z
        stamp = stamp_xy if stamp_xy == stamp_z else stamp_z
        ps = PoseStamped()
        ps.header = self._header(stamp)
        ps.pose.position = _point(sx, sy, sz)
        ps.pose.orientation.w = 1.0
        self._nav_pts.append(ps)
        self.nav_path.header = ps.header
        self.nav_path.poses = list(self._nav_pts)
        self.pub_nav.publish(self.nav_path)

    def _on_vmt_markers(self, msg: MarkerArray) -> None:
        """Route estimate namespaces onto independently selectable topics."""
        est = MarkerArray()
        cov = MarkerArray()
        ori = MarkerArray()
        for m in msg.markers:
            if m.action == Marker.DELETEALL:
                est.markers.append(m)
                cov.markers.append(m)
                ori.markers.append(m)
                continue
            if m.ns in _NS_ESTIMATE:
                est.markers.append(m)
            elif m.ns in _NS_COV:
                cov.markers.append(m)
            elif m.ns in _NS_ORI:
                ori.markers.append(m)
        self.pub_est.publish(est)
        self.pub_cov.publish(cov)
        self.pub_ori.publish(ori)

    def _on_detections(self, msg: Detection3DArray) -> None:
        arr = MarkerArray()
        header = self._header(msg.header.stamp)
        for det in msg.detections:
            mid = parse_marker_id(str(det.id))
            if mid is None:
                key = str(det.id)
                if key not in self._unmatched:
                    self.get_logger().warn(
                        f"unmatched / non-integer detection id={det.id!r}")
                    self._unmatched.add(key)
                continue
            if mid not in self.markers_by_id:
                key = str(mid)
                if key not in self._unmatched:
                    self.get_logger().warn(f"unmatched marker identity id={mid}")
                    self._unmatched.add(key)
                text = Marker()
                text.header = header
                text.ns = "err_unmatched"
                text.id = mid if mid < 1_000_000 else hash(key) & 0x7FFFFFFF
                text.type = Marker.TEXT_VIEW_FACING
                text.action = Marker.ADD
                text.scale.z = 0.2
                text.color = _color(1, 0.2, 0.2)
                p = det.results[0].pose.pose.position if det.results else Point()
                text.pose.position = p
                text.pose.orientation.w = 1.0
                text.text = f"UNMATCHED {mid}"
                arr.markers.append(text)
                continue
            if not det.results:
                continue
            gt = self.markers_by_id[mid]
            pose = det.results[0].pose.pose
            p_est = np.array(
                [pose.position.x, pose.position.y, pose.position.z], float)
            p_gt = np.array(gt["position_enu_m"], float)
            e = p_est - p_gt
            e_norm = float(np.linalg.norm(e))
            q_est = np.array([
                pose.orientation.x, pose.orientation.y,
                pose.orientation.z, pose.orientation.w], float)
            e_theta = physical_orientation_error_rad(q_est, gt["quaternion_wxyz"])
            e_deg = math.degrees(e_theta)

            line = Marker()
            line.header = header
            line.ns = "err_line"
            line.id = mid
            line.type = Marker.LINE_LIST
            line.action = Marker.ADD
            line.scale.x = 0.03
            line.color = _color(1.0, 0.2, 0.85)
            line.pose.orientation.w = 1.0
            line.points.append(_point(*p_gt))
            line.points.append(_point(*p_est))
            arr.markers.append(line)

            text = Marker()
            text.header = header
            text.ns = "err_text"
            text.id = mid
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.scale.z = 0.18
            text.color = _color(1.0, 0.3, 0.9)
            mid_p = 0.5 * (p_gt + p_est)
            text.pose.position = _point(mid_p[0], mid_p[1], mid_p[2] + 0.3)
            text.pose.orientation.w = 1.0
            age = ""
            if det.header.stamp.sec or det.header.stamp.nanosec:
                age = (
                    f" stamp={det.header.stamp.sec}."
                    f"{det.header.stamp.nanosec:09d}")
            text.text = f"id={mid} |e|={e_norm:.2f}m θ={e_deg:.1f}°{age}"
            arr.markers.append(text)

        self.pub_err.publish(arr)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--catalog", type=Path, default=None)
    parser.add_argument("--mission", type=Path, default=None)
    parser.add_argument("--marker-side-length-m", type=float, default=1.5)
    parser.add_argument("--frame-id", default="odom")
    parser.add_argument("--path-max-poses", type=int, default=4000)
    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    node = VmtBenchmarkViz(
        catalog_path=args.catalog,
        mission_path=args.mission,
        configured_side_length_m=args.marker_side_length_m,
        frame_id=args.frame_id,
        path_max_poses=args.path_max_poses,
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):  # noqa: BLE001 — ExternalShutdown ok
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
