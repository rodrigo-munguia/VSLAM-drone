from __future__ import annotations

from pathlib import Path
from unittest import mock

import pytest

from vslam_replay.bag_io import load_bag_metadata
from vslam_replay.config_loader import load_replay_config
from vslam_replay.operator_settings import playback_settings_from_raw
from vslam_replay.paths import repo_root
from vslam_replay.playback_plan import build_playback_plan, estimator_input_topics
from vslam_replay.localslam_launch import build_localslam_launch_argv
from vslam_replay.plot2_launch import (
    build_plot2_launch_argv,
    build_plot_bridge_argv,
    plot2_topic_map,
    resolve_viewer,
)
from vslam_replay.run_replay import ReplayOrchestrator, classify_replay_success
from vslam_replay.diagnostics import FindingCollector
from vslam_replay.validator import ValidationResult


def test_invalid_playback_rate_rejected():
    with pytest.raises(ValueError, match="rate"):
        playback_settings_from_raw({}, -1.0, None)


def test_playback_plan_topics_and_remaps(tmp_path: Path):
    cfg = load_replay_config(
        repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml",
        bag_override=str(tmp_path),
    )
    meta = mock.Mock()
    meta.topic_map.return_value = {
        "/slam/camera2/image": object(),
        "/slam/camera2/camera_info": object(),
        "/slam/attitude": object(),
        "/slam/range": object(),
        "/slam/isaac/altitude": object(),
        "/slam/truth/odom": object(),
        "/tf_static": object(),
    }
    meta.storage_identifier = "mcap"
    plan = build_playback_plan(
        cfg,
        meta,
        tmp_path,
        rate=2.0,
        publish_clock=True,
        start_paused=True,
        extra_bag_topics=["/tf_static"],
    )
    assert "/slam/truth/odom" in plan.topics
    assert "/tf_static" in plan.topics
    assert "/clock" not in plan.topics
    argv = plan.bag_play_argv()
    assert "ros2" in argv and "bag" in argv and "play" in argv
    assert "-r" in argv and "2.0" in argv
    assert "--clock-topics-all" in argv
    assert "--start-paused" in argv
    assert plan.remaps == []
    assert argv.count("--topics") == 1
    topics_idx = argv.index("--topics")
    topic_args = []
    for item in argv[topics_idx + 1 :]:
        if item.startswith("-"):
            break
        topic_args.append(item)
    assert "/slam/attitude" in topic_args
    assert "/tf_static" in topic_args
    assert "/slam/camera2/image" in topic_args


def test_jazzy_topics_flag_last_wins():
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--topics", type=str, default=[], nargs="+")
    repeated = parser.parse_args(
        ["--topics", "/slam/attitude", "--topics", "/tf_static"]
    )
    grouped = parser.parse_args(["--topics", "/slam/attitude", "/tf_static"])
    assert repeated.topics == ["/tf_static"]
    assert grouped.topics == ["/slam/attitude", "/tf_static"]


def test_classify_early_player_exit_is_failure():
    assert not classify_replay_success(
        player_rc=0,
        player_wall_s=1.0,
        expected_play_s=309.0,
        consumed=0,
        est_rows=0,
    )
    assert classify_replay_success(
        player_rc=0,
        player_wall_s=310.0,
        expected_play_s=309.0,
        consumed=20000,
        est_rows=9000,
    )


def test_ground_truth_not_in_estimator_inputs():
    cfg = load_replay_config(
        repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    )
    inputs = estimator_input_topics(cfg)
    assert "/slam/truth/odom" not in inputs
    assert "/EKFslam/image" in inputs


def test_localslam_launch_uses_effective_yaml(tmp_path: Path):
    cfg = load_replay_config(
        repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    )
    eff = tmp_path / "effective_localslam_params.yaml"
    eff.write_text(
        "/EKFslam:\n  ros__parameters:\n    Calibration_source: yaml\n"
        "    Altitude_input_mode: derived_altitude\n",
        encoding="utf-8",
    )
    argv = build_localslam_launch_argv(cfg, eff, use_sim_time=True)
    assert any(a.startswith("params_file:=") for a in argv)
    assert "use_sim_time:=true" in argv
    assert "calibration_source:=yaml" in argv
    assert "image_topic:=/slam/camera2/image" in argv


def test_domain_propagation_in_env():
    from vslam_replay.localslam_launch import launch_env

    env = launch_env(91, repo_root() / "install/setup.bash")
    assert env["ROS_DOMAIN_ID"] == "91"


def test_fatal_preflight_prevents_launch(tmp_path: Path):
    cfg_path = repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    out = tmp_path / "out"
    orch = ReplayOrchestrator(str(tmp_path / "missing_bag"), cfg_path, out, 1.0, None)
    with mock.patch(
        "vslam_replay.run_replay.validate_dataset",
        return_value=ValidationResult(
            success=False,
            bag_uri="x",
            profile="localslam_no_velocity",
            collector=FindingCollector(),
        ),
    ):
        with mock.patch("vslam_replay.run_replay.start_logged_process") as start:
            result = orch.execute()
            start.assert_not_called()
    assert not result.success
    assert result.exit_code == 1


def test_viewer_none_and_plot2_and_reject_rviz():
    assert resolve_viewer("none", {}) == "none"
    assert resolve_viewer("plot2", {}) == "plot2"
    assert resolve_viewer(None, {"estimator": {"launch": {"viewer": "none"}}}) == "none"
    with pytest.raises(ValueError, match="RViz"):
        resolve_viewer("rviz2", {})


def test_plot2_launch_wires_localslam_public_topics():
    cfg = load_replay_config(
        repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    )
    argv = build_plot2_launch_argv(cfg)
    assert str(repo_root() / "tools/rosbag_replay/launch/replay_plot2.launch.py") in argv
    assert "odometry_topic:=/EKFslam/odometry" in argv
    assert "path_topic:=/EKFslam/path" in argv
    assert "landmarks_topic:=/EKFslam/landmarks" in argv
    assert "frame_topic:=/vslam_replay/plot_frame" in argv
    assert "gt_topic:=/vslam_replay/plot_gt" in argv
    wiring = plot2_topic_map()
    assert wiring["axis_transform"] == "none_copy_published_coordinates"
    assert wiring["Subscribe_global_outputs"] is False
    bridge = build_plot_bridge_argv(cfg)
    assert "--image-topic" in bridge and "/slam/camera2/image" in bridge
    assert "/slam/truth/odom" in bridge
    assert "/EKFslam/" not in " ".join(bridge)


def test_ros_domain_from_config():
    cfg = load_replay_config(
        repo_root() / "tools/rosbag_replay/config/uav_accelerator_b1c_prepared.yaml"
    )
    pb = playback_settings_from_raw(cfg.raw, None, None)
    assert pb.ros_domain_id == 220
    assert pb.rate == 1.0