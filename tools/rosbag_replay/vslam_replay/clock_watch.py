#!/usr/bin/env python3
"""Terminate bag playback when /clock acquisition time reaches a ceiling (bounded replay)."""
from __future__ import annotations

import argparse
import os
import signal
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock


class ClockStopWatcher(Node):
    def __init__(self, stop_acq_s: float, target_pgid: int) -> None:
        super().__init__("vslam_replay_clock_watch")
        self.set_parameters([])
        self._stop = stop_acq_s
        self._pgid = target_pgid
        self._done = False
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Clock, "/clock", self._on_clock, qos)

    def _on_clock(self, msg: Clock) -> None:
        if self._done:
            return
        clock_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        if clock_s >= self._stop:
            self._done = True
            self.get_logger().info(
                f"clock {clock_s:.6f} >= stop {self._stop:.6f}; signaling pgid {self._pgid}"
            )
            try:
                os.killpg(self._pgid, signal.SIGTERM)
            except ProcessLookupError:
                pass


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--stop-acq-s", type=float, required=True)
    parser.add_argument("--target-pgid", type=int, required=True)
    args = parser.parse_args(argv)
    rclpy.init()
    node = ClockStopWatcher(args.stop_acq_s, args.target_pgid)
    try:
        while rclpy.ok() and not node._done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())