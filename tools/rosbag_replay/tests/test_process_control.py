from __future__ import annotations

import os
import subprocess
import sys
import time
from pathlib import Path

from vslam_replay.process_control import pids_in_group, terminate_process_group
from vslam_replay.ros_subprocess import ManagedProcess


def _sleep_proc(seconds: float = 30.0) -> subprocess.Popen:
    return subprocess.Popen(
        [sys.executable, "-c", f"import time; time.sleep({seconds})"],
        start_new_session=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def test_terminate_kills_session_child(tmp_path: Path):
    popen = _sleep_proc()
    log = tmp_path / "sleep.log"
    log.write_text("", encoding="utf-8")
    managed = ManagedProcess("sleep", popen, log)
    time.sleep(0.1)
    assert popen.poll() is None
    managed.terminate(grace_sec=2.0)
    assert popen.poll() is not None
    assert pids_in_group(managed.pgid) == []


def test_cleanup_after_group_leader_exits():
    script = (
        "import os, time, sys\n"
        "pid = os.fork()\n"
        "if pid == 0:\n"
        "    time.sleep(30)\n"
        "    os._exit(0)\n"
        "print(f'{os.getpgid(0)} {pid}', flush=True)\n"
        "os._exit(0)\n"
    )
    parent = subprocess.Popen(
        [sys.executable, "-c", script],
        start_new_session=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    line = parent.stdout.readline().strip()
    parent.wait(timeout=2.0)
    pgid_s, child_s = line.split()
    pgid = int(pgid_s)
    child = int(child_s)
    time.sleep(0.05)
    assert child in pids_in_group(pgid)
    assert parent.poll() is not None
    survivors = terminate_process_group(pgid, extra_pids=[child], sigint_sec=0.4, sigterm_sec=0.4)
    time.sleep(0.1)
    assert survivors == []
    assert child not in pids_in_group(pgid)
    try:
        os.kill(child, 0)
        alive = True
    except OSError:
        alive = False
    assert not alive


def test_repeated_terminate_is_idempotent(tmp_path: Path):
    popen = _sleep_proc()
    managed = ManagedProcess("sleep", popen, tmp_path / "x.log")
    managed.terminate(grace_sec=2.0)
    managed.terminate(grace_sec=1.0)
    assert popen.poll() is not None
