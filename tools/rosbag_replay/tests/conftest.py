import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return ROOT.parents[1]


@pytest.fixture(scope="session")
def require_rosbag2():
    pytest.importorskip("rosbag2_py")
    pytest.importorskip("rclpy")