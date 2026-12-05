from __future__ import annotations

from unittest.mock import MagicMock, patch

import pytest
import rclpy
from rosgraph_msgs.msg import Clock

from vslam_replay.lifecycle_scheduler import (
    RecordedLifecycleScheduler,
    StepPhase,
    validate_schedule_document,
)


@pytest.fixture
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _tick_clock(node: RecordedLifecycleScheduler, t: float) -> None:
    msg = Clock()
    msg.clock.sec = int(t)
    msg.clock.nanosec = int(round((t - int(t)) * 1e9))
    node._on_clock(msg)


def test_clock_only_sets_pending_not_dispatch(ros_context, tmp_path):
    node = RecordedLifecycleScheduler(
        start_acq_s=100.0,
        stop_acq_s=200.0,
        reset_before_start=False,
        activate_visual_cmd=False,
        output_path=tmp_path / "out.json",
        service_timeout_sec=1.0,
    )
    with patch.object(node, "_dispatch_step") as dispatch:
        _tick_clock(node, 100.0)
        _tick_clock(node, 150.0)
        assert node._pending_start
        assert not node.start_completed
        dispatch.assert_not_called()
    node.destroy_node()


def test_threshold_once_pending_start(ros_context, tmp_path):
    node = RecordedLifecycleScheduler(
        start_acq_s=100.0,
        stop_acq_s=200.0,
        reset_before_start=False,
        activate_visual_cmd=False,
        output_path=tmp_path / "out.json",
        service_timeout_sec=1.0,
    )
    _tick_clock(node, 99.0)
    assert not node._pending_start
    _tick_clock(node, 100.0)
    _tick_clock(node, 101.0)
    assert node._pending_start
    assert node._start_action.threshold_reached
    node.destroy_node()


def test_failed_reset_blocks_enable(ros_context, tmp_path):
    node = RecordedLifecycleScheduler(
        start_acq_s=10.0,
        stop_acq_s=20.0,
        reset_before_start=True,
        activate_visual_cmd=False,
        output_path=tmp_path / "out.json",
        service_timeout_sec=0.1,
    )
    node._start_action.threshold_reached = True
    node._pending_start = True

    def fail_reset(step_name, step_rec):
        step_rec.mark_dispatched()
        step_rec.mark_response(success=False, message="reset failed")
        return False

    with patch.object(node, "_dispatch_step", side_effect=fail_reset):
        node._advance_start()
    assert not node.start_completed
    assert node._fatal_error
    assert len(node._start_action.steps) == 1
    assert node._start_action.steps[0].service == "/EKFslam/reset"
    node.destroy_node()


def test_successful_reset_then_enable(ros_context, tmp_path):
    from vslam_replay.lifecycle_scheduler import ServiceStepRecord

    node = RecordedLifecycleScheduler(
        start_acq_s=10.0,
        stop_acq_s=20.0,
        reset_before_start=True,
        activate_visual_cmd=False,
        output_path=tmp_path / "out.json",
        service_timeout_sec=1.0,
    )
    node._start_action.threshold_reached = True
    node._pending_start = True
    reset_rec = ServiceStepRecord("/EKFslam/reset")
    reset_rec.mark_dispatched()
    reset_rec.mark_response(success=True, message="ok")
    node._start_action.steps.append(reset_rec)
    node._start_step_idx = 1
    enable_dispatched: list[str] = []

    def capture_enable(step_name, step_rec):
        enable_dispatched.append(step_name)
        step_rec.mark_dispatched()
        fut = MagicMock()
        fut.done.return_value = True
        fut.result.return_value = MagicMock(success=True, message="ekf loop enabled")
        node._inflight_future = fut
        node._inflight_step = step_rec
        return True

    with patch.object(node, "_dispatch_step", side_effect=capture_enable):
        node._advance_start()
    assert enable_dispatched == ["/EKFslam/enable:true"]
    node._finish_inflight()
    node._advance_start()
    assert node.start_completed
    node.destroy_node()


def test_validate_schedule_document():
    ok, _ = validate_schedule_document(
        {
            "success": True,
            "exactly_once": {
                "start_slam_completed": True,
                "stop_slam_completed": True,
            },
            "actions": [{"name": "start_slam", "completed": True}],
        }
    )
    assert ok
    bad, reason = validate_schedule_document({"success": False, "note": "boom"})
    assert not bad
    assert "boom" in reason