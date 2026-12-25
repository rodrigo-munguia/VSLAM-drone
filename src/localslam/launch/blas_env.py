"""Process-scoped LocalSLAM BLAS backend selection for ROS launch.

Mirrors tools/ensure_localslam_blas.sh. Must run before the component
container process starts (libraries load at process start).
"""

from __future__ import annotations

import os
import platform
from pathlib import Path
from typing import Dict, List, Optional, Tuple


def _triplet() -> str:
    machine = platform.machine()
    if machine in ("x86_64", "AMD64"):
        return "x86_64-linux-gnu"
    if machine in ("aarch64", "arm64"):
        return "aarch64-linux-gnu"
    if machine.startswith("arm"):
        return "arm-linux-gnueabihf"
    return f"{machine}-linux-gnu"


def _dir_has_openblas(path: Path) -> bool:
    if not path.is_dir():
        return False
    for name in ("libopenblas.so", "libopenblas.so.0"):
        if (path / name).exists():
            return True
    if any(path.glob("libopenblas*.so*")):
        return True
    return False


def discover_openblas_libdir(
    explicit: Optional[str] = None,
) -> Optional[Path]:
    if explicit:
        p = Path(explicit).expanduser().resolve()
        if not _dir_has_openblas(p):
            raise FileNotFoundError(
                f"LSLAM_OPENBLAS_LIBDIR set but OpenBLAS not found in: {p}"
            )
        return p
    triplet = _triplet()
    root = os.environ.get("EKF_REPO_ROOT") or os.environ.get("LOCALSLAM_REPO_ROOT")
    home = Path.home()
    candidates = [
        Path(f"/usr/lib/{triplet}/openblas-pthread"),
        Path(f"/usr/lib/{triplet}/openblas-openmp"),
        Path(f"/usr/lib/{triplet}/openblas-serial"),
        Path("/usr/lib/openblas-pthread"),
        Path("/usr/lib/openblas"),
    ]
    if root:
        candidates.append(Path(root) / "deps" / "openblas-pthread")
    candidates.extend(
        [
            home / ".local" / "lib" / triplet / "openblas-pthread",
            home / ".local" / "lib" / "openblas-pthread",
        ]
    )
    for c in candidates:
        if _dir_has_openblas(c):
            return c.resolve()
    return None


def _strip_openblas(ld: str) -> str:
    parts = [p for p in ld.split(":") if p and "openblas" not in p]
    return ":".join(parts)


def resolve_blas_environment(
    backend: Optional[str] = None,
) -> Tuple[Dict[str, str], List[str]]:
    """Return (env updates, log lines). Raises on openblas-required miss."""
    mode = (backend or os.environ.get("LSLAM_BLAS_BACKEND") or "auto").lower()
    if mode not in ("auto", "openblas", "system"):
        raise ValueError(
            f"LSLAM_BLAS_BACKEND must be auto|openblas|system (got: {mode})"
        )

    env: Dict[str, str] = {
        "LSLAM_BLAS_BACKEND": mode,
        "LSLAM_BLAS_REQUESTED": mode,
        "OPENBLAS_NUM_THREADS": "1",
        "GOTO_NUM_THREADS": "1",
        "OMP_NUM_THREADS": "1",
    }
    logs: List[str] = []
    ld = _strip_openblas(os.environ.get("LD_LIBRARY_PATH", ""))

    if mode == "system":
        env["LD_LIBRARY_PATH"] = ld
        env["LSLAM_BLAS_EFFECTIVE"] = "system"
        env.pop("LSLAM_BLAS_FALLBACK", None)
        logs.append("localslam_blas: requested=system effective=system threads=1")
        return env, logs

    explicit = os.environ.get("LSLAM_OPENBLAS_LIBDIR")
    ob = discover_openblas_libdir(explicit)
    if ob is not None:
        env["LD_LIBRARY_PATH"] = f"{ob}:{ld}" if ld else str(ob)
        env["LSLAM_BLAS_EFFECTIVE"] = "openblas"
        env["LSLAM_OPENBLAS_RESOLVED_LIBDIR"] = str(ob)
        logs.append(
            f"localslam_blas: requested={mode} effective=openblas "
            f"libdir={ob} threads=1"
        )
        return env, logs

    if mode == "openblas":
        raise FileNotFoundError(
            "OpenBLAS required (LSLAM_BLAS_BACKEND=openblas) but not found. "
            "Install: sudo apt-get install -y libopenblas0-pthread "
            "or set LSLAM_OPENBLAS_LIBDIR."
        )

    env["LD_LIBRARY_PATH"] = ld
    env["LSLAM_BLAS_EFFECTIVE"] = "system"
    env["LSLAM_BLAS_FALLBACK"] = "1"
    logs.append(
        "localslam_blas: requested=auto effective=system "
        "(OpenBLAS unavailable; fallback) threads=1"
    )
    return env, logs
