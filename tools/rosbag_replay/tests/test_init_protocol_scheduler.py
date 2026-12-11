from __future__ import annotations

from unittest.mock import MagicMock, patch

import pytest
import rclpy
from rosgraph_msgs.msg import Clock

from vslam_replay.lifecycle_scheduler import RecordedLifecycleScheduler


@pytest.fixture
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _tick(node: RecordedLifecycleScheduler, t: float) -> None:
    msg = Clock()
    msg.clock.sec = int(t)
    msg.clock.nanosec = int(round((t - int(t)) * 1e9))
    node._on_clock(msg)


def test_reset_acq_fires_before_start_enable(ros_context, tmp_path):
    node = RecordedLifecycleScheduler(
        start_acq_s=10.0,
        stop_acq_s=20.0,
        reset_before_start=False,
        activate_visual_cmd=False,
        output_path=tmp_path / "sched.json",
        service_timeout_sec=1.0,
        reset_acq_s=7.0,
        external_xy_align_service="",
    )
    _tick(node, 6.9)
    assert not node._pending_reset
    _tick(node, 7.0)
    assert node._pending_reset
    assert not node._pending_start
    _tick(node, 10.0)
    assert node._pending_start
    node.destroy_node()


def test_early_reset_does_not_block_enable_steps(ros_context, tmp_path):
    from vslam_replay.lifecycle_scheduler import ServiceStepRecord, StepPhase

    node = RecordedLifecycleScheduler(
        start_acq_s=10.0,
        stop_acq_s=20.0,
        reset_before_start=False,
        activate_visual_cmd=False,
        output_path=tmp_path / "sched.json",
        service_timeout_sec=1.0,
        reset_acq_s=7.0,
    )
    node._reset_action.threshold_reached = True
    node._pending_reset = True
    reset_rec = ServiceStepRecord("/EKFslam/reset")
    reset_rec.mark_dispatched()
    reset_rec.mark_response(success=True, message="ok")
    node._reset_action.steps.append(reset_rec)
    node._reset_step_idx = 1
    node._advance_reset()
    assert node._reset_action.completed
    node._start_action.threshold_reached = True
    node._pending_start = True

    def ok_enable(step_name, step_rec):
        step_rec.mark_dispatched()
        fut = MagicMock()
        fut.done.return_value = True
        fut.result.return_value = MagicMock(success=True, message="ok")
        node._inflight_future = fut
        node._inflight_step = step_rec
        return True

    with patch.object(node, "_dispatch_step", side_effect=ok_enable):
        node._advance_start()
    assert node._start_action.steps[0].service == "/EKFslam/enable:true"
    node.destroy_node()