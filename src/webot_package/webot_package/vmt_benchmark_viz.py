#!/usr/bin/env python3
"""VMT benchmark visualization / evaluation overlays (A8a3 + A8b4).

Publishes GT markers, estimate–GT errors, UAV pose/heading, recent path,
marker observation activity, and trajectories. Does not participate in
detection, PnP, EKF, or control.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import ColorRGBA, Header, String
from visualization_msgs.msg import Marker, MarkerArray
from vision_msgs.msg import Detection3DArray

from webot_package.mission_contract import load_mission
from webot_package.mission_geometry import compile_mission
from webot_package.vmt_benchmark_activity import (
    ACTIVITY_ACCEPTED,
    ACTIVITY_REJECTED,
    MarkerActivity,
    clear_activities,
    prune_expired,
    recent_path_prune,
    stamp_went_backward,
    update_activities_from_observations,
)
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

# Estimate namespaces forwarded for independently selectable RViz layers.
_NS_ESTIMATE = frozenset({"vmt_outline", "vmt_axes", "vmt_text"})
_NS_COV = frozenset({"vmt_cov"})
_NS_ORI = frozenset({"vmt_ori_unc"})

# Visualization scale exaggeration for the UAV body graphic (pose unchanged).
UAV_BODY_SCALE = 2.5


def _color(r, g, b, a=1.0) -> ColorRGBA:
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def _point(x, y, z) -> Point:
    return Point(x=float(x), y=float(y), z=float(z))


def _stamp_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _yaw_from_quat_xyzw(q) -> float:
    # yaw about world Z (ENU), Hamilton xyzw.
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class VmtBenchmarkViz(Node):
    def __init__(
        self,
        *,
        catalog_path: Path | None,
        mission_path: Path | None,
        configured_side_length_m: float,
        frame_id: str,
        path_max_poses: int,
        gt_outline_width_m: float = 0.025,
        activity_duration_s: float = 0.5,
        recent_path_history_s: float = 5.0,
        uav_body_scale: float = UAV_BODY_SCALE,
        publish_gt_uav: bool = False,
        publish_observation_links: bool = True,
    ):
        super().__init__("vmt_benchmark_viz")
        self.frame_id = frame_id
        self.path_max = int(path_max_poses)
        self.gt_outline_width_m = float(gt_outline_width_m)
        self.activity_duration_s = float(activity_duration_s)
        self.recent_path_history_s = float(recent_path_history_s)
        self.uav_body_scale = float(uav_body_scale)
        self.publish_gt_uav = bool(publish_gt_uav)
        self.publish_observation_links = bool(publish_observation_links)

        catalog_file = catalog_path or resolve_markers_gt_path()
        self.catalog = load_catalog(catalog_file)
        self.side_length_m = require_side_length(
            self.catalog, configured_side_length_m)
        self.markers_by_id = {int(m["id"]): m for m in self.catalog["markers"]}
        self.get_logger().info(
            f"loaded catalog {catalog_file} L={self.side_length_m} m "
            f"ids={sorted(self.markers_by_id)} "
            f"gt_outline={self.gt_outline_width_m} m "
            f"activity={self.activity_duration_s}s "
            f"recent_path={self.recent_path_history_s}s "
            f"uav_scale={self.uav_body_scale}x")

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
        self.pub_recent = self.create_publisher(
            PathMsg, "/vmt_benchmark/recent_path", RELIABLE)
        self.pub_est = self.create_publisher(
            MarkerArray, "/vmt_benchmark/estimated_markers", RELIABLE)
        self.pub_cov = self.create_publisher(
            MarkerArray, "/vmt_benchmark/position_covariance", RELIABLE)
        self.pub_ori = self.create_publisher(
            MarkerArray, "/vmt_benchmark/orientation_uncertainty", RELIABLE)
        self.pub_uav = self.create_publisher(
            MarkerArray, "/vmt_benchmark/uav", RELIABLE)
        self.pub_active = self.create_publisher(
            MarkerArray, "/vmt_benchmark/active_markers", RELIABLE)
        self.pub_links = self.create_publisher(
            MarkerArray, "/vmt_benchmark/observation_links", RELIABLE)

        self.truth_path = PathMsg()
        self.truth_path.header.frame_id = frame_id
        self.nav_path = PathMsg()
        self.nav_path.header.frame_id = frame_id
        self.recent_path = PathMsg()
        self.recent_path.header.frame_id = frame_id
        self._truth_pts: deque[PoseStamped] = deque(maxlen=self.path_max)
        self._nav_pts: deque[PoseStamped] = deque(maxlen=self.path_max)
        self._recent_samples: list[tuple[int, PoseStamped]] = []
        self._nav_xy = None
        self._nav_z = None
        self._nav_att = None  # (qx,qy,qz,qw, stamp)
        self._composed_nav_pose: PoseStamped | None = None
        self._last_truth_pose: PoseStamped | None = None
        self._unmatched: set[str] = set()
        self._activities: dict[int, MarkerActivity] = {}
        self._est_positions: dict[int, tuple[float, float, float]] = {}
        self._last_diag_stamp_ns: int | None = None
        self._last_clock_resets = 0
        self._known_active_ids: set[int] = set()
        self._known_error_ids: set[int] = set()
        self._known_link_ids: set[int] = set()

        self._publish_ground_truth()
        if mission_path is not None:
            self._publish_reference(mission_path)
        else:
            self.get_logger().warn("no mission path; reference_path empty")

        self.create_subscription(
            Detection3DArray, "/vmt/detections", self._on_detections, RELIABLE)
        self.create_subscription(
            MarkerArray, "/vmt/markers", self._on_vmt_markers, RELIABLE)
        self.create_subscription(
            PoseStamped, "/payload/truth/aircraft/pose", self._on_truth, RELIABLE)
        self.create_subscription(
            PointStamped, "/payload/external_position_xy", self._on_nav_xy, RELIABLE)
        self.create_subscription(
            PointStamped, "/payload/navigation_altitude", self._on_nav_z, RELIABLE)
        self.create_subscription(
            Imu, "/payload/imu", self._on_imu, RELIABLE)
        self.create_subscription(
            String, "/vmt/frame_diagnostics", self._on_frame_diagnostics, RELIABLE)

        self.create_timer(2.0, self._publish_ground_truth)
        self.create_timer(0.1, self._tick_activity)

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
            outline.scale.x = self.gt_outline_width_m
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
        ps.header = self._header(msg.header.stamp)
        ps.pose = msg.pose
        self._last_truth_pose = ps
        self._truth_pts.append(ps)
        self.truth_path.header = ps.header
        self.truth_path.poses = list(self._truth_pts)
        self.pub_truth.publish(self.truth_path)
        if self.publish_gt_uav:
            self._publish_uav_markers(include_nav=True)

    def _on_imu(self, msg: Imu) -> None:
        o = msg.orientation
        # Stabilize quaternion double-cover so RViz ARROW (+X) does not flip.
        x, y, z, w = float(o.x), float(o.y), float(o.z), float(o.w)
        if w < 0.0:
            x, y, z, w = -x, -y, -z, -w
        n = math.sqrt(x * x + y * y + z * z + w * w)
        if n < 1e-9:
            return
        x, y, z, w = x / n, y / n, z / n, w / n
        self._nav_att = (x, y, z, w, msg.header.stamp)
        self._try_compose_nav()

    def _on_nav_xy(self, msg: PointStamped) -> None:
        self._nav_xy = (msg.point.x, msg.point.y, msg.header.stamp)
        self._try_compose_nav()

    def _on_nav_z(self, msg: PointStamped) -> None:
        self._nav_z = (msg.point.z, msg.header.stamp)
        self._try_compose_nav()

    def _try_compose_nav(self) -> None:
        if self._nav_xy is None or self._nav_z is None:
            return
        # Require matched XY/Z stamps (same policy as VMT split matcher intent).
        sx, sy, stamp_xy = self._nav_xy
        sz, stamp_z = self._nav_z
        if stamp_xy != stamp_z:
            return
        stamp = stamp_xy
        # Attitude is asynchronous (typically 8 ms vs position 32 ms). Always use
        # the latest AHRS quaternion once available — never fall back to identity
        # when stamps differ (that caused cyan heading to flip vs GT).
        if self._nav_att is None:
            return
        ax, ay, az, aw, _stamp_att = self._nav_att

        ps = PoseStamped()
        ps.header = self._header(stamp)
        ps.pose.position = _point(sx, sy, sz)
        ps.pose.orientation.x = ax
        ps.pose.orientation.y = ay
        ps.pose.orientation.z = az
        ps.pose.orientation.w = aw

        stamp_ns = _stamp_ns(stamp)
        if stamp_went_backward(
            self._recent_samples[-1][0] if self._recent_samples else None,
            stamp_ns,
        ):
            self._on_sim_reset("nav stamp rewind")

        prev = self._composed_nav_pose
        same_position_stamp = (
            prev is not None and prev.header.stamp == stamp
        )
        self._composed_nav_pose = ps

        if not same_position_stamp:
            self._nav_pts.append(ps)
            self.nav_path.header = ps.header
            self.nav_path.poses = list(self._nav_pts)
            self.pub_nav.publish(self.nav_path)

            self._recent_samples.append((stamp_ns, ps))
            self._recent_samples = recent_path_prune(
                self._recent_samples,
                now_ns=stamp_ns,
                history_s=self.recent_path_history_s,
            )
            self.recent_path.header = ps.header
            self.recent_path.poses = [p for _, p in self._recent_samples]
            self.pub_recent.publish(self.recent_path)

        self._publish_uav_markers(include_nav=True)

    def _publish_uav_markers(self, *, include_nav: bool) -> None:
        arr = MarkerArray()
        if include_nav and self._composed_nav_pose is not None:
            self._append_aircraft_graphic(
                arr, self._composed_nav_pose, ns_prefix="nav",
                color=_color(0.05, 0.95, 0.95), scale=self.uav_body_scale)
        if self.publish_gt_uav and self._last_truth_pose is not None:
            self._append_aircraft_graphic(
                arr, self._last_truth_pose, ns_prefix="gt",
                color=_color(0.2, 0.95, 0.35, 0.85), scale=self.uav_body_scale * 0.85)
        elif not self.publish_gt_uav:
            # Ensure previously latched GT namespaces are removed when disabled.
            for ns in ("gt_body", "gt_hub", "gt_heading", "gt_ground"):
                m = Marker()
                m.header = self._header()
                m.ns = ns
                m.id = 0
                m.action = Marker.DELETE
                arr.markers.append(m)
        if arr.markers:
            self.pub_uav.publish(arr)

    def _append_aircraft_graphic(
        self,
        arr: MarkerArray,
        pose: PoseStamped,
        *,
        ns_prefix: str,
        color: ColorRGBA,
        scale: float,
    ) -> None:
        header = pose.header
        p = pose.pose.position
        q = pose.pose.orientation
        yaw = _yaw_from_quat_xyzw(q)
        c, s = math.cos(yaw), math.sin(yaw)
        # Body size (m) before visualization scale exaggeration.
        arm = 0.18 * scale
        body_z = 0.06 * scale

        # Cross body (quadrotor X) in horizontal plane at attitude yaw.
        body = Marker()
        body.header = header
        body.ns = f"{ns_prefix}_body"
        body.id = 0
        body.type = Marker.LINE_LIST
        body.action = Marker.ADD
        body.scale.x = 0.06 * scale
        body.color = color
        body.pose.orientation.w = 1.0
        for dx, dy in ((arm, arm), (arm, -arm), (-arm, arm), (-arm, -arm)):
            # Rotate body offsets by yaw (ENU).
            bx = c * dx - s * dy
            by = s * dx + c * dy
            body.points.append(_point(p.x, p.y, p.z))
            body.points.append(_point(p.x + bx, p.y + by, p.z))
        arr.markers.append(body)

        # Central disc.
        disc = Marker()
        disc.header = header
        disc.ns = f"{ns_prefix}_hub"
        disc.id = 0
        disc.type = Marker.SPHERE
        disc.action = Marker.ADD
        disc.scale.x = disc.scale.y = disc.scale.z = body_z
        disc.color = color
        disc.pose.position = _point(p.x, p.y, p.z)
        disc.pose.orientation = q
        arr.markers.append(disc)

        # Forward heading arrow in the horizontal plane (yaw only).
        # Points-mode avoids RViz ARROW +X quaternion flips when AHRS w≈0
        # or when pitch/roll would tilt the shaft away from ground-plane yaw.
        arrow_len = 0.9 * scale
        arrow = Marker()
        arrow.header = header
        arrow.ns = f"{ns_prefix}_heading"
        arrow.id = 0
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.scale.x = 0.08 * scale  # shaft diameter
        arrow.scale.y = 0.16 * scale  # head diameter
        arrow.scale.z = 0.0
        arrow.color = color
        arrow.pose.orientation.w = 1.0
        arrow.points.append(_point(p.x, p.y, p.z))
        arrow.points.append(
            _point(p.x + arrow_len * c, p.y + arrow_len * s, p.z))
        arr.markers.append(arrow)

        # Vertical drop to ground projection (z=0).
        drop = Marker()
        drop.header = header
        drop.ns = f"{ns_prefix}_ground"
        drop.id = 0
        drop.type = Marker.LINE_LIST
        drop.action = Marker.ADD
        drop.scale.x = 0.03 * scale
        drop.color = _color(color.r, color.g, color.b, 0.55)
        drop.pose.orientation.w = 1.0
        drop.points.append(_point(p.x, p.y, p.z))
        drop.points.append(_point(p.x, p.y, 0.0))
        arr.markers.append(drop)

    def _on_sim_reset(self, reason: str) -> None:
        self.get_logger().warn(f"viz reset: {reason}")
        clear_activities(self._activities)
        self._recent_samples.clear()
        self.recent_path.poses = []
        self.pub_recent.publish(self.recent_path)
        self._publish_activity_markers(now_ns=0, force_clear=True)
        empty = MarkerArray()
        self.pub_links.publish(empty)

    def _on_frame_diagnostics(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        stamp_ns = int(payload.get("stamp_ns", 0))
        resets = int(payload.get("clock_resets", 0))
        if resets > self._last_clock_resets:
            self._last_clock_resets = resets
            self._on_sim_reset(f"clock_resets={resets}")
        if stamp_went_backward(self._last_diag_stamp_ns, stamp_ns):
            self._on_sim_reset("diagnostics stamp rewind")
        self._last_diag_stamp_ns = stamp_ns

        observations = payload.get("observations") or []
        update_activities_from_observations(
            self._activities,
            stamp_ns=stamp_ns,
            observations=observations,
            duration_s=self.activity_duration_s,
            positions=self._est_positions,
        )
        # Explicit Tentative expiration (A8b5a): drop activity + cached pose.
        for ex in payload.get("expired") or []:
            try:
                mid = int(ex.get("id"))
            except (TypeError, ValueError):
                continue
            self._activities.pop(mid, None)
            self._est_positions.pop(mid, None)
        self._publish_activity_markers(now_ns=stamp_ns)
        if self.publish_observation_links:
            self._publish_observation_links(stamp_ns=stamp_ns)

    def _tick_activity(self) -> None:
        now = self.get_clock().now()
        now_ns = int(now.nanoseconds)
        # Prefer latest diagnostics stamp domain when available.
        ref = self._last_diag_stamp_ns if self._last_diag_stamp_ns is not None else now_ns
        # No recent frames (VMT processing stopped): expire on simulation time.
        # Without sim time the two clocks may be unrelated.
        idle = (self.get_clock().ros_time_is_active
                and now_ns > ref + int(self.activity_duration_s * 1e9))
        if idle:
            ref = now_ns
        prune_expired(self._activities, ref)
        self._publish_activity_markers(now_ns=ref)
        if idle and self.publish_observation_links and self._known_link_ids:
            self._publish_observation_links(stamp_ns=ref)

    def _publish_activity_markers(
        self, *, now_ns: int, force_clear: bool = False
    ) -> None:
        arr = MarkerArray()
        header = self._header()
        if self._last_diag_stamp_ns is not None:
            header.stamp.sec = int(self._last_diag_stamp_ns // 1_000_000_000)
            header.stamp.nanosec = int(self._last_diag_stamp_ns % 1_000_000_000)

        live = set(self._activities.keys())
        # DELETE markers that expired since last publish.
        for mid in list(self._known_active_ids - live):
            for ns in ("activity_halo", "activity_text"):
                m = Marker()
                m.header = header
                m.ns = ns
                m.id = mid
                m.action = Marker.DELETE
                arr.markers.append(m)
        self._known_active_ids = set(live)

        if force_clear:
            # Explicit DELETEALL for activity namespaces.
            for ns in ("activity_halo", "activity_text"):
                m = Marker()
                m.header = header
                m.ns = ns
                m.id = 0
                m.action = Marker.DELETEALL
                arr.markers.append(m)
            self.pub_active.publish(arr)
            return

        for mid, act in self._activities.items():
            if act.expire_ns <= now_ns and self._last_diag_stamp_ns is not None:
                continue
            pos = act.position
            if pos is None and mid in self.markers_by_id:
                p = self.markers_by_id[mid]["position_enu_m"]
                pos = (float(p[0]), float(p[1]), float(p[2]))
            if pos is None:
                continue
            accepted = act.state == ACTIVITY_ACCEPTED
            col = _color(0.1, 0.95, 0.25) if accepted else _color(0.95, 0.15, 0.15)
            halo = Marker()
            halo.header = header
            halo.ns = "activity_halo"
            halo.id = mid
            halo.type = Marker.CYLINDER
            halo.action = Marker.ADD
            # Slightly larger than marker side for visibility; does not alter pose.
            halo.scale.x = self.side_length_m * 1.15
            halo.scale.y = self.side_length_m * 1.15
            halo.scale.z = 0.04
            halo.color = _color(col.r, col.g, col.b, 0.35)
            halo.pose.position = _point(pos[0], pos[1], pos[2])
            halo.pose.orientation.w = 1.0
            arr.markers.append(halo)

            text = Marker()
            text.header = header
            text.ns = "activity_text"
            text.id = mid
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.scale.z = 0.28
            text.color = col
            text.pose.position = _point(
                pos[0], pos[1], pos[2] + 0.35 * self.side_length_m)
            text.pose.orientation.w = 1.0
            label = "ACCEPTED" if accepted else "REJECTED"
            text.text = f"ID {mid} — {label}"
            arr.markers.append(text)

        self.pub_active.publish(arr)

    def _publish_observation_links(self, *, stamp_ns: int) -> None:
        """Association lines from current nav pose to recently accepted markers.

        Not a geometric measurement ray from historical camera pose.
        """
        arr = MarkerArray()
        if self._composed_nav_pose is None:
            self.pub_links.publish(arr)
            return
        header = self._header(self._composed_nav_pose.header.stamp)
        cam = self._composed_nav_pose.pose.position
        for mid, act in self._activities.items():
            if act.state != ACTIVITY_ACCEPTED:
                continue
            if act.expire_ns <= stamp_ns:
                continue
            pos = act.position
            if pos is None and mid in self.markers_by_id:
                p = self.markers_by_id[mid]["position_enu_m"]
                pos = (float(p[0]), float(p[1]), float(p[2]))
            if pos is None:
                continue
            line = Marker()
            line.header = header
            line.ns = "obs_link"
            line.id = mid
            line.type = Marker.LINE_LIST
            line.action = Marker.ADD
            line.scale.x = 0.04
            line.color = _color(0.2, 1.0, 0.6, 0.8)
            line.pose.orientation.w = 1.0
            line.points.append(_point(cam.x, cam.y, cam.z))
            line.points.append(_point(*pos))
            arr.markers.append(line)
        # Delete stale link ids.
        live = {m.id for m in arr.markers}
        for mid in list(getattr(self, "_known_link_ids", set()) - live):
            m = Marker()
            m.header = header
            m.ns = "obs_link"
            m.id = mid
            m.action = Marker.DELETE
            arr.markers.append(m)
        self._known_link_ids = live
        self.pub_links.publish(arr)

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
        live: set[int] = set()
        for det in msg.detections:
            mid = parse_marker_id(str(det.id))
            if mid is None:
                key = str(det.id)
                if key not in self._unmatched:
                    self.get_logger().warn(
                        f"unmatched / non-integer detection id={det.id!r}")
                    self._unmatched.add(key)
                continue
            live.add(mid)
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
            self._est_positions[mid] = (
                float(p_est[0]), float(p_est[1]), float(p_est[2]))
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

        # Explicit DELETE for estimates no longer in the bank (A8b5a expiration).
        for mid in self._known_error_ids - live:
            for ns in ("err_line", "err_text", "err_unmatched"):
                m = Marker()
                m.header = header
                m.ns = ns
                m.id = mid
                m.action = Marker.DELETE
                arr.markers.append(m)
            self._est_positions.pop(mid, None)
        self._known_error_ids = live
        self.pub_err.publish(arr)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--catalog", type=Path, default=None)
    parser.add_argument("--mission", type=Path, default=None)
    parser.add_argument("--marker-side-length-m", type=float, default=1.5)
    parser.add_argument("--frame-id", default="odom")
    parser.add_argument("--path-max-poses", type=int, default=4000)
    parser.add_argument("--gt-outline-width-m", type=float, default=0.025)
    parser.add_argument("--activity-duration-s", type=float, default=0.5)
    parser.add_argument("--recent-path-history-s", type=float, default=5.0)
    parser.add_argument("--uav-body-scale", type=float, default=UAV_BODY_SCALE)
    parser.add_argument(
        "--gt-uav",
        action="store_true",
        help="Also publish ground-truth UAV overlay (off by default)",
    )
    parser.add_argument("--no-observation-links", action="store_true")
    args, ros_args = parser.parse_known_args(argv)

    rclpy.init(args=ros_args)
    node = VmtBenchmarkViz(
        catalog_path=args.catalog,
        mission_path=args.mission,
        configured_side_length_m=args.marker_side_length_m,
        frame_id=args.frame_id,
        path_max_poses=args.path_max_poses,
        gt_outline_width_m=args.gt_outline_width_m,
        activity_duration_s=args.activity_duration_s,
        recent_path_history_s=args.recent_path_history_s,
        uav_body_scale=args.uav_body_scale,
        publish_gt_uav=bool(args.gt_uav),
        publish_observation_links=not args.no_observation_links,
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
