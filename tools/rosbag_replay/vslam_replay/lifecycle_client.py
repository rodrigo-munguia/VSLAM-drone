"""rclpy lifecycle client (wall-time) — avoids sim-time deadlock while bag is paused."""
from __future__ import annotations

import time
from contextlib import contextmanager
from typing import Iterator, Optional

import rclpy
from interfaces.msg import EstimatorReference
from interfaces.srv import SimpleServ
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosbag2_interfaces.srv import Resume
from std_srvs.srv import SetBool


class LifecycleClient(Node):
    def __init__(self) -> None:
        super().__init__("vslam_replay_lifecycle_client")
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, False)])
        self._enable = self.create_client(SetBool, "/EKFslam/enable")
        # Unqualified service name (same graph convention as control/keyboard clients).
        self._visual = self.create_client(SimpleServ, "/ekf_run_service")
        self._resume = self.create_client(Resume, "/rosbag2_player/resume")
        qos_ref = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._ref_sub = None
        self._ref_valid: Optional[bool] = None
        self.create_subscription(
            EstimatorReference,
            "/EKFslam/estimator_reference",
            self._on_ref,
            qos_ref,
        )

    def _on_ref(self, msg: EstimatorReference) -> None:
        if msg.valid:
            self._ref_valid = True

    def _wait_service(self, client, timeout_sec: float) -> bool:
        return client.wait_for_service(timeout_sec=timeout_sec)

    def enable_estimator(self, timeout_sec: float = 45.0) -> bool:
        if not self._wait_service(self._enable, timeout_sec):
            return False
        req = SetBool.Request()
        req.data = True
        fut = self._enable.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout_sec)
        return fut.done() and fut.result() is not None and fut.result().success

    def activate_visual(self, timeout_sec: float = 20.0) -> bool:
        if not self._wait_service(self._visual, timeout_sec):
            return False
        req = SimpleServ.Request()
        req.cmd = ord("v")
        fut = self._visual.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout_sec)
        return fut.done() and fut.result() is not None and bool(fut.result().response)

    def resume_player(self, timeout_sec: float = 20.0) -> bool:
        if not self._wait_service(self._resume, timeout_sec):
            return False
        req = Resume.Request()
        fut = self._resume.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout_sec)
        return fut.done() and fut.result() is not None

    def wait_init(self, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if self._ref_valid:
                return True
            rclpy.spin_once(self, timeout_sec=0.2)
        return bool(self._ref_valid)


@contextmanager
def lifecycle_session(domain_id: int) -> Iterator[LifecycleClient]:
    import os

    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    rclpy.init()
    node = LifecycleClient()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()