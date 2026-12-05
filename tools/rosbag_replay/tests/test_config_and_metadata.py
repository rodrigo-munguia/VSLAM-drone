"""Tests that do not require rosbag2_py."""
from pathlib import Path

import pytest
import yaml

from vslam_replay.bag_io import load_bag_metadata
from vslam_replay.config_loader import load_replay_config
from vslam_replay.inspect_cmd import inspect_dict


def test_load_config_syntax(tmp_path, repo_root):
    cfg_path = repo_root / "tools/rosbag_replay/config/uav_accelerator_b1.yaml"
    cfg = load_replay_config(cfg_path, bag_override="/tmp/bag")
    assert cfg.dataset_profile == "localslam_no_velocity"
    assert cfg.streams["monocular_camera"].bag_topic == "/slam/camera/image"


def test_inspect_metadata_uav_bag(repo_root):
    bag = Path(
        "/home/rmung/DEV/projects/uav_accelerator/runtime/slam_runs/reference/"
        "b1-20261202-160304/bag"
    )
    if not bag.exists():
        pytest.skip("UAV reference bag not present on this machine")
    meta = load_bag_metadata(bag)
    data = inspect_dict(meta)
    assert data["storage_format"] == "mcap"
    assert any(t["name"] == "/slam/camera/image" for t in data["topics"])