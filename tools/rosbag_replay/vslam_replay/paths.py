"""Repository and config path resolution."""
from __future__ import annotations

import os
from pathlib import Path


def repo_root() -> Path:
    """EKF-MonoSLAM-Range-To-Base root (parent of tools/)."""
    here = Path(__file__).resolve()
    # tools/rosbag_replay/vslam_replay -> repo root
    return here.parents[3]


def artifacts_root() -> Path:
    """Ignored canonical tree for experiments, datasets, runtime logs, and tmp."""
    return repo_root() / "artifacts"


def ensure_artifact_dirs() -> Path:
    """Create artifacts/{experiments,datasets,runtime,tmp} if missing."""
    root = artifacts_root()
    for name in ("experiments", "datasets", "runtime", "tmp"):
        (root / name).mkdir(parents=True, exist_ok=True)
    return root


def resolve_config_path(path: str, config_dir: Path) -> Path:
    p = Path(path)
    if p.is_absolute():
        return p
    cand = config_dir / p
    if cand.exists():
        return cand
    cand2 = repo_root() / p
    return cand2