#!/usr/bin/env python3
"""Dispatch LocalSLAM enable/disable at recorded acquisition times using /clock."""
from __future__ import annotations

import argparse
import json
import signal
import sys
import time
from dataclasses import asdict, dataclass, field
from enum import Enum
from pathlib import Path
from typing import Any, Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool, Trigger


class StepPhase(str, Enum):
    IDLE = "idle"
    DISPATCHED = "dispatched"
    RESPONSE_RECEIVED = "response_received"
    SUCCESS = "success"
    FAILED = "failed"


@dataclass
class ServiceStepRecord:
    service: str
    phase: str = StepPhase.IDLE.value
    success: bool = False
    message: str = ""

    def mark_dispatched(self) -> None:
        self.phase = StepPhase.DISPATCHED.value

    def mark_response(self, *, success: bool, message: str) -> None:
        self.phase = StepPhase.RESPONSE_RECEIVED.value
        self.success = success
        self.message = message
        self.phase = StepPhase.SUCCESS.value if success else StepPhase.FAILED.value


@dataclass
class LifecycleActionRecord:
    name: str
    requested_acq_s: float
    threshold_reached: bool = False
    threshold_clock_s: float = 0.0
    activation_error_s: float = 0.0
    completed: bool = False
    steps: List[ServiceStepRecord] = field(default_factory=list)
    error: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return {
            "name": self.name,
            "requested_acq_s": self.requested_acq_s,
            "threshold_reached": self.threshold_reached,
            "threshold_clock_s": self.threshold_clock_s,
            "activation_error_s": self.activation_error_s,
            "completed": self.completed,
            "steps": [asdict(s) for s in self.steps],
            "error": self.error,
        }


class RecordedLifecycleScheduler(Node):
    def __init__(
        self,
        *,
        start_acq_s: float,
        stop_acq_s: float,
        reset_before_start: bool,
        activate_visual_cmd: bool,
        output_path: Path,
        service_timeout_sec: float,
        reset_acq_s: Optional[float] = None,
        external_xy_align_service: str = "",
    ) -> None:
        super().__init__("vslam_replay_lifecycle_scheduler")
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self._start_acq_s = start_acq_s
        self._stop_acq_s = stop_acq_s
        if reset_acq_s is not None:
            reset_before_start = False
        self._reset_before_start = reset_before_start
        self._activate_visual_cmd = activate_visual_cmd
        self._output_path = output_path
        self._service_timeout = service_timeout_sec
        self._reset_acq_s = reset_acq_s
        self._align_service = (external_xy_align_service or "").strip()
        self._align_client = None
        if self._align_service:
            self._align_client = self.create_client(Trigger, self._align_service)

        self._start_action = LifecycleActionRecord("start_slam", start_acq_s)
        self._stop_action = LifecycleActionRecord("stop_slam", stop_acq_s)
        self._reset_action = (
            LifecycleActionRecord("reset_estimator", float(reset_acq_s))
            if reset_acq_s is not None
            else None
        )
        self._pending_start = False
        self._pending_stop = False
        self._pending_reset = False
        self._start_step_idx = 0
        self._reset_step_idx = 0
        self._stop_started = False

        self._inflight_future = None
        self._inflight_step: Optional[ServiceStepRecord] = None
        self._inflight_deadline_mono = 0.0
        self._fatal_error = ""

        self._enable = self.create_client(SetBool, "/EKFslam/enable")
        self._reset = self.create_client(Trigger, "/EKFslam/reset")
        self._visual = None
        if activate_visual_cmd:
            from interfaces.srv import SimpleServ

            self._visual = self.create_client(SimpleServ, "/ekf_run_service")

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Clock, "/clock", self._on_clock, qos)
        self.get_logger().info(
            "Recorded lifecycle scheduler: start=%.9f stop=%.9f reset_at_start=%s "
            "reset_acq_s=%s align=%s visual_cmd=%s"
            % (
                start_acq_s,
                stop_acq_s,
                reset_before_start,
                reset_acq_s,
                self._align_service or "none",
                activate_visual_cmd,
            )
        )

    @property
    def start_completed(self) -> bool:
        return self._start_action.completed

    @property
    def stop_completed(self) -> bool:
        return self._stop_action.completed

    def _on_clock(self, msg: Clock) -> None:
        clock_s = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        if (
            self._reset_action is not None
            and not self._reset_action.threshold_reached
            and clock_s >= self._reset_acq_s
            and not self._pending_reset
            and not self._reset_action.completed
        ):
            self._reset_action.threshold_reached = True
            self._reset_action.threshold_clock_s = clock_s
            self._reset_action.activation_error_s = clock_s - self._reset_acq_s
            self._pending_reset = True
        if (
            not self._start_action.threshold_reached
            and clock_s >= self._start_acq_s
            and not self._pending_start
            and not self._start_action.completed
        ):
            self._start_action.threshold_reached = True
            self._start_action.threshold_clock_s = clock_s
            self._start_action.activation_error_s = clock_s - self._start_acq_s
            self._pending_start = True
        if (
            self._start_action.completed
            and not self._stop_action.threshold_reached
            and clock_s >= self._stop_acq_s
            and not self._pending_stop
            and not self._stop_action.completed
        ):
            self._stop_action.threshold_reached = True
            self._stop_action.threshold_clock_s = clock_s
            self._stop_action.activation_error_s = clock_s - self._stop_acq_s
            self._pending_stop = True

    def _planned_start_steps(self) -> List[str]:
        steps: List[str] = []
        if self._reset_before_start:
            steps.append("/EKFslam/reset")
        steps.append("/EKFslam/enable:true")
        if self._activate_visual_cmd:
            steps.append("/ekf_run_service:v")
        return steps

    def _wait_service_client(self, client, label: str) -> bool:
        remaining = max(0.0, self._inflight_deadline_mono - time.monotonic())
        if remaining <= 0.0:
            return False
        return client.wait_for_service(timeout_sec=min(self._service_timeout, remaining))

    def _dispatch_step(self, step_name: str, step_rec: ServiceStepRecord) -> bool:
        """Begin async service call; returns False if service unavailable."""
        self._inflight_step = step_rec
        self._inflight_deadline_mono = time.monotonic() + self._service_timeout
        step_rec.mark_dispatched()
        if step_name == "/EKFslam/reset":
            if not self._wait_service_client(self._reset, "reset"):
                step_rec.mark_response(success=False, message="service unavailable")
                return False
            self._inflight_future = self._reset.call_async(Trigger.Request())
            return True
        if step_name.startswith("/slam/external_position/align_estimator_epoch"):
            if self._align_client is None:
                step_rec.mark_response(success=False, message="align client missing")
                return False
            if not self._wait_service_client(self._align_client, "align_estimator_epoch"):
                step_rec.mark_response(success=False, message="service unavailable")
                return False
            self._inflight_future = self._align_client.call_async(Trigger.Request())
            return True
        if step_name == "/EKFslam/enable:true":
            if not self._wait_service_client(self._enable, "enable"):
                step_rec.mark_response(success=False, message="service unavailable")
                return False
            req = SetBool.Request()
            req.data = True
            self._inflight_future = self._enable.call_async(req)
            return True
        if step_name == "/EKFslam/enable:false":
            if not self._wait_service_client(self._enable, "enable false"):
                step_rec.mark_response(success=False, message="service unavailable")
                return False
            req = SetBool.Request()
            req.data = False
            self._inflight_future = self._enable.call_async(req)
            return True
        if step_name == "/ekf_run_service:v":
            if self._visual is None:
                step_rec.mark_response(success=False, message="visual client missing")
                return False
            if not self._wait_service_client(self._visual, "ekf_run_service"):
                step_rec.mark_response(success=False, message="service unavailable")
                return False
            from interfaces.srv import SimpleServ

            req = SimpleServ.Request()
            req.cmd = ord("v")
            self._inflight_future = self._visual.call_async(req)
            return True
        step_rec.mark_response(success=False, message=f"unknown step {step_name}")
        return False

    def _finish_inflight(self) -> None:
        step = self._inflight_step
        fut = self._inflight_future
        self._inflight_future = None
        self._inflight_step = None
        if step is None or fut is None:
            return
        if not fut.done():
            step.mark_response(success=False, message="timeout")
            return
        try:
            res = fut.result()
        except Exception as exc:  # pragma: no cover - rclpy failure path
            step.mark_response(success=False, message=str(exc))
            return
        if res is None:
            step.mark_response(success=False, message="null response")
            return
        if hasattr(res, "response"):
            ok = bool(res.response)
            msg = "response true" if ok else "response false"
        else:
            ok = bool(getattr(res, "success", False))
            msg = str(getattr(res, "message", "") or "")
        step.mark_response(success=ok, message=msg or ("ok" if ok else "failed"))

    def _pump_inflight(self) -> None:
        if self._inflight_future is None:
            return
        if time.monotonic() > self._inflight_deadline_mono:
            self._finish_inflight()
            return
        if self._inflight_future.done():
            self._finish_inflight()

    def tick_services(self) -> None:
        """Process pending lifecycle actions (call from main loop only)."""
        if self._fatal_error:
            return
        if self._inflight_future is not None and not self._inflight_future.done():
            if time.monotonic() > self._inflight_deadline_mono:
                self._finish_inflight()
            return
        if self._inflight_future is not None and self._inflight_future.done():
            self._finish_inflight()

        if self._pending_reset and self._reset_action is not None and not self._reset_action.completed:
            self._advance_reset()
            return
        if self._pending_start and not self._start_action.completed:
            self._advance_start()
            return
        if self._pending_stop and not self._stop_action.completed:
            self._advance_stop()

    def _planned_reset_steps(self) -> List[str]:
        steps: List[str] = ["/EKFslam/reset"]
        if self._align_service:
            steps.append(self._align_service)
        return steps

    def _advance_reset(self) -> None:
        assert self._reset_action is not None
        planned = self._planned_reset_steps()
        while self._reset_step_idx < len(planned):
            if len(self._reset_action.steps) > self._reset_step_idx:
                cur = self._reset_action.steps[self._reset_step_idx]
                if cur.phase == StepPhase.SUCCESS.value:
                    self._reset_step_idx += 1
                    continue
                if cur.phase == StepPhase.FAILED.value:
                    self._reset_action.error = cur.message
                    self._pending_reset = False
                    self._fatal_error = cur.message
                    return
                return
            step_name = planned[self._reset_step_idx]
            step_rec = ServiceStepRecord(step_name)
            self._reset_action.steps.append(step_rec)
            if not self._dispatch_step(step_name, step_rec):
                if step_rec.phase == StepPhase.FAILED.value:
                    self._reset_action.error = step_rec.message
                    self._pending_reset = False
                    self._fatal_error = step_rec.message
                return
            return
        self._reset_action.completed = True
        self._pending_reset = False
        self.get_logger().info(
            "reset_estimator completed at threshold_clock=%.9f"
            % self._reset_action.threshold_clock_s
        )

    def _advance_start(self) -> None:
        planned = self._planned_start_steps()
        while self._start_step_idx < len(planned):
            if len(self._start_action.steps) > self._start_step_idx:
                cur = self._start_action.steps[self._start_step_idx]
                if cur.phase == StepPhase.SUCCESS.value:
                    self._start_step_idx += 1
                    continue
                if cur.phase == StepPhase.FAILED.value:
                    self._start_action.error = cur.message
                    self._pending_start = False
                    self._fatal_error = cur.message
                    return
                return
            step_name = planned[self._start_step_idx]
            step_rec = ServiceStepRecord(service=step_name)
            self._start_action.steps.append(step_rec)
            if not self._dispatch_step(step_name, step_rec):
                if step_rec.phase == StepPhase.FAILED.value:
                    self._start_action.error = step_rec.message
                    self._pending_start = False
                    self._fatal_error = step_rec.message
                return
            return
        self._start_action.completed = True
        self._pending_start = False
        self.get_logger().info(
            "start_slam completed at threshold_clock=%.9f"
            % self._start_action.threshold_clock_s
        )
        self.write_result(success=False, note="start_slam completed; stop_slam pending")

    def _advance_stop(self) -> None:
        if not self._stop_started:
            step_rec = ServiceStepRecord(service="/EKFslam/enable:false")
            self._stop_action.steps.append(step_rec)
            self._stop_started = True
            if not self._dispatch_step("/EKFslam/enable:false", step_rec):
                if step_rec.phase == StepPhase.FAILED.value:
                    self._stop_action.error = step_rec.message
                    self._pending_stop = False
                    self._fatal_error = step_rec.message
            return
        step = self._stop_action.steps[0]
        if step.phase in (StepPhase.SUCCESS.value, StepPhase.FAILED.value):
            if step.phase == StepPhase.SUCCESS.value:
                self._stop_action.completed = True
                self._pending_stop = False
                self.get_logger().info(
                    "stop_slam completed at threshold_clock=%.9f"
                    % self._stop_action.threshold_clock_s
                )
                self.write_result(success=True, note="")
            else:
                self._stop_action.error = step.message
                self._pending_stop = False
                self._fatal_error = step.message

    def write_result(self, *, success: bool, note: str = "") -> None:
        actions = []
        if self._reset_action is not None:
            actions.append(self._reset_action.to_dict())
        actions.extend([self._start_action.to_dict(), self._stop_action.to_dict()])
        payload = {
            "schema": "vslam_replay_lifecycle_schedule/2",
            "requested": {
                "start_slam_acq_s": self._start_acq_s,
                "stop_slam_acq_s": self._stop_acq_s,
                "reset_before_start": self._reset_before_start,
                "reset_acq_s": self._reset_acq_s,
                "external_xy_align_service": self._align_service,
                "activate_visual_command": self._activate_visual_cmd,
            },
            "actions": actions,
            "exactly_once": {
                "start_slam_threshold": self._start_action.threshold_reached,
                "start_slam_completed": self._start_action.completed,
                "stop_slam_threshold": self._stop_action.threshold_reached,
                "stop_slam_completed": self._stop_action.completed,
            },
            "success": success,
            "note": note,
            "error": self._fatal_error,
        }
        self._output_path.parent.mkdir(parents=True, exist_ok=True)
        self._output_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


def validate_schedule_document(doc: Dict[str, Any]) -> tuple[bool, str]:
    if not doc:
        return False, "lifecycle_schedule.json missing or empty"
    if not doc.get("success"):
        return False, doc.get("note") or doc.get("error") or "schedule success=false"
    eo = doc.get("exactly_once") or {}
    if not eo.get("start_slam_completed"):
        return False, "start_slam not completed"
    if not eo.get("stop_slam_completed"):
        return False, "stop_slam not completed"
    for action in doc.get("actions") or []:
        if not action.get("completed"):
            return False, f"{action.get('name')} action not completed"
    return True, ""


def scheduler_run_success(node: RecordedLifecycleScheduler, note: str = "") -> bool:
    return (
        node.start_completed
        and node.stop_completed
        and not node._fatal_error
        and note == ""
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--start-acq-s", type=float, required=True)
    parser.add_argument("--stop-acq-s", type=float, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--reset-before-start", action="store_true")
    parser.add_argument("--reset-acq-s", type=float, default=None)
    parser.add_argument("--external-xy-align-service", type=str, default="")
    parser.add_argument("--activate-visual", action="store_true")
    parser.add_argument("--service-timeout-sec", type=float, default=45.0)
    args = parser.parse_args()

    rclpy.init()
    node = RecordedLifecycleScheduler(
        start_acq_s=args.start_acq_s,
        stop_acq_s=args.stop_acq_s,
        reset_before_start=args.reset_before_start,
        activate_visual_cmd=args.activate_visual,
        output_path=args.output,
        service_timeout_sec=args.service_timeout_sec,
        reset_acq_s=args.reset_acq_s,
        external_xy_align_service=args.external_xy_align_service,
    )
    stop = {"done": False}

    def _stop_handler(*_a):
        stop["done"] = True

    signal.signal(signal.SIGINT, _stop_handler)
    signal.signal(signal.SIGTERM, _stop_handler)
    note = ""
    try:
        while rclpy.ok() and not stop["done"]:
            rclpy.spin_once(node, timeout_sec=0.2)
            node.tick_services()
            while node._inflight_future is not None and rclpy.ok():
                if node._inflight_future.done():
                    node.tick_services()
                    break
                if time.monotonic() > node._inflight_deadline_mono:
                    node.tick_services()
                    break
                rclpy.spin_once(node, timeout_sec=0.05)
                node.tick_services()
        if not node._start_action.threshold_reached:
            note = "start_slam threshold never reached (/clock missing or playback too short)"
        elif not node.start_completed:
            note = node._start_action.error or "start_slam incomplete"
        elif not node._stop_action.threshold_reached:
            note = "stop_slam threshold never reached before scheduler exit"
        elif not node.stop_completed:
            note = node._stop_action.error or "stop_slam incomplete"
    except Exception as exc:
        note = f"scheduler exception: {exc}"
        node._fatal_error = str(exc)
    finally:
        ok = scheduler_run_success(node, note)
        node.write_result(success=ok, note=note)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())