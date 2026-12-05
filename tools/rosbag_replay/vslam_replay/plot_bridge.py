#!/usr/bin/env python3
"""Eval-only adapters for Plot2 during bag replay.

Forwards camera images and ground-truth odometry into Plot2's existing
subscriptions. Positions are copied unchanged (no D / yaw / origin transforms).
Does not publish onto LocalSLAM measurement topics.
"""
from __future__ import annotations

import argparse
import sys

import rclpy
from geometry_msgs.msg import PointStamped
from interfaces.msg import Frame
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image


class PlotEvalBridge(Node):
    def __init__(self, image_topic: str, gt_odom_topic: str | None) -> None:
        super().__init__("vslam_replay_plot_bridge")
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self._pub_frame = self.create_publisher(Frame, "/vslam_replay/plot_frame", 10)
        self._pub_gt = self.create_publisher(PointStamped, "/vslam_replay/plot_gt", 10)
        self.create_subscription(Image, image_topic, self._on_image, 10)
        if gt_odom_topic:
            self.create_subscription(Odometry, gt_odom_topic, self._on_gt, 10)
        self.get_logger().info(
            "Plot eval bridge image=%s gt_odom=%s (no extra axis transform)"
            % (image_topic, gt_odom_topic or "none")
        )

    def _on_image(self, msg: Image) -> None:
        out = Frame()
        out.img = msg
        out.range = 0.0
        out.time = int(msg.header.stamp.sec) * 1000 + int(msg.header.stamp.nanosec) // 1_000_000
        self._pub_frame.publish(out)

    def _on_gt(self, msg: Odometry) -> None:
        p = PointStamped()
        p.header = msg.header
        p.point = msg.pose.pose.position
        self._pub_gt.publish(p)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--image-topic", required=True)
    parser.add_argument("--gt-odom-topic", default="")
    args, _unknown = parser.parse_known_args()
    rclpy.init()
    node = PlotEvalBridge(args.image_topic, args.gt_odom_topic or None)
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
