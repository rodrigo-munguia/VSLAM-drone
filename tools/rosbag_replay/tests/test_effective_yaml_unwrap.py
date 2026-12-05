from __future__ import annotations

from pathlib import Path

from vslam_replay.effective_yaml import write_effective_localslam_yaml
from vslam_replay.estimator_params import load_localslam_params, unwrap_estimator_parameters
from vslam_replay.paths import repo_root


def test_unwrap_nested_lslam_block():
    nested = {
        "/webotbridge": {"ros__parameters": {"Sigma_Alt": 0.05}},
        "/lslam": {
            "ros__parameters": {
                "Range_assoc_max_m": 150.0,
                "Visual_init_feats_method": "undelayed_range",
                "Visual_update": True,
            }
        },
        "Mono_cam_2_robot_axis_z": -1.57,
    }
    flat = unwrap_estimator_parameters(nested)
    assert flat["Range_assoc_max_m"] == 150.0
    assert flat["Visual_init_feats_method"] == "undelayed_range"
    assert flat["Mono_cam_2_robot_axis_z"] == -1.57
    assert "/lslam" not in flat
    assert "/webotbridge" not in flat


def test_quad_params_effective_yaml_is_flat(tmp_path: Path):
    src = repo_root() / "config/quad_params_no_velocity_tfa300l.yaml"
    out = tmp_path / "effective_localslam_params.yaml"
    write_effective_localslam_yaml(src, out, None, None, {"Mono_cam_2_robot_axis_z": -1.57})
    params = load_localslam_params(out)
    assert params["Range_assoc_min_m"] == 0.1
    assert params["Range_assoc_max_m"] == 150.0
    assert params["Visual_init_feats_method"] == "undelayed_range"
    assert params["Visual_update"] is True
    assert params["Mono_cam_2_robot_axis_z"] == -1.57
    assert "/lslam" not in params
    assert "/webotbridge" not in params
