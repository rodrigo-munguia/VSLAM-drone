"""Owned process-group lifecycle for standalone replay.

Children are started in a new session so a terminal Ctrl+C reaches only the
orchestrator. Cleanup must therefore signal each owned process group
explicitly (SIGINT → SIGTERM → SIGKILL) and must not assume the group leader
is still alive.
"""
from __future__ import annotations

import os
import signal
import time
from pathlib import Path
from typing import Iterable, List, Optional, Sequence, Set


def pids_in_group(pgid: int) -> List[int]:
    found: List[int] = []
    proc = Path("/proc")
    if not proc.is_dir():
        return found
    for entry in proc.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        try:
            if os.getpgid(pid) == pgid:
                found.append(pid)
        except (ProcessLookupError, PermissionError, OSError):
            continue
    return found


def descendant_pids(root_pid: int) -> List[int]:
    """Best-effort children of root_pid via /proc (includes nested descendants)."""
    children_by_ppid: dict[int, List[int]] = {}
    proc = Path("/proc")
    if not proc.is_dir():
        return []
    for entry in proc.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        try:
            stat = (entry / "stat").read_text(encoding="utf-8")
        except (OSError, UnicodeError):
            continue
        rparen = stat.rfind(")")
        if rparen < 0:
            continue
        fields = stat[rparen + 2 :].split()
        if len(fields) < 2:
            continue
        try:
            ppid = int(fields[1])
        except ValueError:
            continue
        children_by_ppid.setdefault(ppid, []).append(pid)
    out: List[int] = []
    stack = list(children_by_ppid.get(root_pid, []))
    seen: Set[int] = set()
    while stack:
        pid = stack.pop()
        if pid in seen:
            continue
        seen.add(pid)
        out.append(pid)
        stack.extend(children_by_ppid.get(pid, []))
    return out


def signal_pids(pids: Iterable[int], sig: int, exclude: Optional[Set[int]] = None) -> None:
    skip = set(exclude or ())
    skip.add(os.getpid())
    for pid in pids:
        if pid in skip:
            continue
        try:
            os.kill(pid, sig)
        except (ProcessLookupError, PermissionError, OSError):
            continue


def signal_group(pgid: int, sig: int) -> bool:
    try:
        os.killpg(pgid, sig)
        return True
    except (ProcessLookupError, PermissionError, OSError):
        signal_pids(pids_in_group(pgid), sig)
        return False


def wait_group_exit(pgid: int, extra_pids: Sequence[int], timeout_sec: float) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        remaining: Set[int] = set()
        if pgid > 0:
            remaining.update(pids_in_group(pgid))
        for pid in extra_pids:
            try:
                os.kill(pid, 0)
                remaining.add(pid)
            except (ProcessLookupError, OSError):
                continue
        remaining.discard(os.getpid())
        if not remaining:
            return True
        time.sleep(0.05)
    return False


def survivors_for_owned_groups(
    groups: Sequence[tuple[int, Sequence[int]]],
) -> List[int]:
    """Live PIDs across registered process groups and explicit extras."""
    me = os.getpid()
    live: set[int] = set()
    for pgid, extras in groups:
        if pgid > 0:
            live.update(pids_in_group(pgid))
        for pid in extras:
            try:
                os.kill(pid, 0)
                live.add(pid)
            except (ProcessLookupError, OSError):
                continue
    live.discard(me)
    return sorted(live)


def terminate_process_group(
    pgid: int,
    *,
    extra_pids: Optional[Sequence[int]] = None,
    sigint_sec: float = 2.0,
    sigterm_sec: float = 2.0,
    sigkill_sec: float = 1.0,
    skip_sigint: bool = False,
) -> List[int]:
    """Escalate signals against an owned process group. Returns surviving PIDs."""
    extras = list(extra_pids or [])
    if pgid > 0:
        if not skip_sigint:
            signal_group(pgid, signal.SIGINT)
            if wait_group_exit(pgid, extras, sigint_sec):
                return []
        signal_group(pgid, signal.SIGTERM)
        signal_pids(extras, signal.SIGTERM)
        if wait_group_exit(pgid, extras, sigterm_sec):
            return []
        signal_group(pgid, signal.SIGKILL)
        signal_pids(extras, signal.SIGKILL)
        wait_group_exit(pgid, extras, sigkill_sec)
    else:
        for sig, wait_s in (
            (signal.SIGINT, sigint_sec),
            (signal.SIGTERM, sigterm_sec),
            (signal.SIGKILL, sigkill_sec),
        ):
            signal_pids(extras, sig)
            if wait_group_exit(-1, extras, wait_s):
                return []

    survivors: List[int] = []
    if pgid > 0:
        survivors.extend(pids_in_group(pgid))
    for pid in extras:
        try:
            os.kill(pid, 0)
            survivors.append(pid)
        except (ProcessLookupError, OSError):
            continue
    me = os.getpid()
    return sorted({p for p in survivors if p != me})
