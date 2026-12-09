from __future__ import annotations

import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from unittest import mock

from vslam_replay.paths import repo_root
from vslam_replay.process_control import pids_in_group, survivors_for_owned_groups
from vslam_replay.run_replay import ReplayOrchestrator
from vslam_replay.ros_subprocess import ManagedProcess


def _sleep_proc(seconds: float = 60.0) -> subprocess.Popen:
    return subprocess.Popen(
        [sys.executable, "-c", f"import time; time.sleep({seconds})"],
        start_new_session=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def test_finalize_kills_owned_group(tmp_path: Path):
    cfg = repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    orch = ReplayOrchestrator(str(tmp_path / "bag"), cfg, tmp_path / "out", 1.0, 91)
    popen = _sleep_proc()
    managed = ManagedProcess("localslam", popen, tmp_path / "s.log")
    orch._append_process(managed)
    time.sleep(0.05)
    assert popen.poll() is None
    orch._cleanup_session(disable_estimator=False, flush_sec=0.0)
    time.sleep(0.15)
    assert popen.poll() is not None
    assert orch._termination["survivors"] == []
    assert orch._session_finalized


def test_finalize_idempotent(tmp_path: Path):
    cfg = repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    orch = ReplayOrchestrator(str(tmp_path / "bag"), cfg, tmp_path / "out", 1.0, 91)
    fake = mock.Mock()
    fake.name = "localslam"
    fake.pgid = 999999
    fake.pid = 999999
    orch._append_process(fake)
    orch._cleanup_session(disable_estimator=False, flush_sec=0.0)
    orch._cleanup_session(disable_estimator=False, flush_sec=0.0)
    assert fake.terminate.call_count == 1


def test_second_interrupt_force_finalize(tmp_path: Path):
    cfg = repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    orch = ReplayOrchestrator(str(tmp_path / "bag"), cfg, tmp_path / "out", 1.0, 91)
    fake = mock.Mock()
    fake.name = "bag_player"
    fake.pgid = 888888
    fake.pid = 888888
    orch._append_process(fake)
    orch._interrupt_count = 2
    orch._cleanup_session(disable_estimator=False, flush_sec=0.0, force=True)
    fake.terminate.assert_called()
    assert fake.terminate.call_args.kwargs.get("force") is True


def test_unrelated_process_not_in_owned_specs(tmp_path: Path):
    foreign = _sleep_proc()
    try:
        fg = os.getpgid(foreign.pid)
        specs = [(fg, [foreign.pid])]
        # Orchestrator with empty ownership should not include foreign pg in cleanup
        cfg = repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
        orch = ReplayOrchestrator(str(tmp_path / "bag"), cfg, tmp_path / "out", 1.0, 91)
        orch._cleanup_session(disable_estimator=False, flush_sec=0.0)
        assert foreign.poll() is None
        assert foreign.pid in survivors_for_owned_groups(specs)
    finally:
        foreign.terminate()
        foreign.wait(timeout=2)


def test_session_start_clears_stale_summary(tmp_path: Path):
    cfg = repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    out = tmp_path / "out"
    out.mkdir()
    (out / "replay_summary.json").write_text("{}", encoding="utf-8")
    orch = ReplayOrchestrator(str(tmp_path / "bag"), cfg, out, 1.0, 91)
    orch._stamp_session_start()
    assert not (out / "replay_summary.json").exists()
    assert (out / "session_start.json").exists()