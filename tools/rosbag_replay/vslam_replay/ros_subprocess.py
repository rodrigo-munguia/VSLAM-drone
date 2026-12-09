"""Subprocess helpers with ROS workspace environment."""
from __future__ import annotations

import os
import subprocess
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

from vslam_replay.process_control import descendant_pids, terminate_process_group


class ManagedProcess:
    def __init__(
        self,
        name: str,
        popen: subprocess.Popen,
        log_path: Path,
        log_file=None,
    ):
        self.name = name
        self.popen = popen
        self.log_path = log_path
        self._log_file = log_file
        try:
            self.pgid = os.getpgid(popen.pid)
        except (ProcessLookupError, OSError):
            self.pgid = popen.pid
        self._closed = False
        self._terminated = False

    @property
    def pid(self) -> int:
        return self.popen.pid

    def poll(self) -> Optional[int]:
        return self.popen.poll()

    def close_log(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._log_file is not None:
            try:
                self._log_file.close()
            except Exception:
                pass

    def terminate(self, grace_sec: float = 8.0, *, force: bool = False) -> int:
        """Terminate this process and its session/process-group members."""
        if self._terminated and not force:
            self.close_log()
            if self.popen.returncode is None:
                return -9
            return int(self.popen.returncode)
        self._terminated = True
        extra = descendant_pids(self.popen.pid)
        extra.append(self.popen.pid)
        if force:
            terminate_process_group(
                self.pgid,
                extra_pids=extra,
                sigint_sec=0.0,
                sigterm_sec=0.1,
                sigkill_sec=0.35,
                skip_sigint=True,
            )
        else:
            per = max(0.4, grace_sec / 3.0)
            terminate_process_group(
                self.pgid,
                extra_pids=extra,
                sigint_sec=per,
                sigterm_sec=per,
                sigkill_sec=max(0.4, per),
            )
        try:
            self.popen.wait(timeout=0.5)
        except Exception:
            pass
        self.close_log()
        if self.popen.returncode is None:
            return -9
        return int(self.popen.returncode)


def start_logged_process(
    name: str,
    argv: Sequence[str],
    *,
    repo_root: Path,
    env: Dict[str, str],
    log_dir: Path,
    cwd: Optional[Path] = None,
) -> ManagedProcess:
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / f"{name}.log"
    logf = open(log_path, "w", encoding="utf-8", buffering=1)
    wrapper = repo_root / "tools/rosbag_replay/run_with_ros_env.sh"
    cmd = [str(wrapper), *argv]
    popen = subprocess.Popen(
        cmd,
        stdin=subprocess.DEVNULL,
        stdout=logf,
        stderr=subprocess.STDOUT,
        env=env,
        cwd=str(cwd) if cwd else None,
        start_new_session=True,
    )
    return ManagedProcess(name, popen, log_path, log_file=logf)


def run_ros_cli(
    argv: Sequence[str],
    *,
    repo_root: Path,
    env: Dict[str, str],
    timeout_sec: float = 30.0,
) -> Tuple[int, str]:
    wrapper = repo_root / "tools/rosbag_replay/run_with_ros_env.sh"
    cmd = [str(wrapper), *argv]
    proc = subprocess.run(
        cmd,
        env=env,
        capture_output=True,
        text=True,
        timeout=timeout_sec,
        check=False,
    )
    out = (proc.stdout or "") + (proc.stderr or "")
    return proc.returncode, out


def _shell_quote(s: str) -> str:
    if not s:
        return "''"
    if all(c.isalnum() or c in "/_-.:=+" for c in s):
        return s
    return "'" + s.replace("'", "'\"'\"'") + "'"