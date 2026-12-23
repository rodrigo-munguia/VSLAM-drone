#!/usr/bin/env python3
"""Standalone Plot2 sidecar for rosbag replay (no Webots, control, or GlobalSLAM).

Wires Plot2 to production LocalSLAM public topics. Subscribe_global_outputs stays
false. Ground-truth PointStamped is produced by the replay eval bridge, not
LocalSLAM.
"""

import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
import yaml


def _bool(text: str) -> bool:
    return text.lower() in ("1", "true", "yes", "on")


def _build(context, *args, **kwargs):
    get_package_share_directory("plot2")
    params_file = LaunchConfiguration("params_file").perform(context)
    params = {"label_logs": "REPLAY", "Subscribe_global_outputs": False}
    if params_file:
        with open(params_file, encoding="utf-8") as f:
            raw = yaml.safe_load(f) or {}
        if isinstance(raw, dict) and "/plot2" in raw:
            params.update(dict(raw["/plot2"].get("ros__parameters") or {}))
        elif isinstance(raw, dict) and "ros__parameters" in raw:
            params.update(dict(raw["ros__parameters"]))
    params["Subscribe_global_outputs"] = False
    use_sim = LaunchConfiguration("use_sim_time").perform(context)
    if use_sim != "":
        params["use_sim_time"] = _bool(use_sim)

    odom = LaunchConfiguration("odometry_topic").perform(context)
    path = LaunchConfiguration("path_topic").perform(context)
    landmarks = LaunchConfiguration("landmarks_topic").perform(context)
    frame = LaunchConfiguration("frame_topic").perform(context)
    gt = LaunchConfiguration("gt_topic").perform(context)
    lslam = LaunchConfiguration("lslam_data_topic").perform(context)

    image = LaunchConfiguration("standard_image_topic").perform(context)
    remaps = []
    if image:
        params["Image_input"] = "standard"
        remaps = [("~/image", image), ("~/image_tracks", "/EKFslam/image_tracks")]

    node = ComposableNode(
        package="plot2",
        plugin="plot2::PLOTscene2",
        name="PLOTscene2",
        parameters=[params],
        remappings=[
            ("odometry", odom),
            ("path", path),
            ("landmarks", landmarks),
            ("Frame_topic", frame),
            ("GT_topic", gt),
            ("lslam_data_topic", lslam),
            *remaps,
        ],
    )
    container = ComposableNodeContainer(
        name="replay_plot2_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[node],
        output="screen",
    )
    return [container]


def generate_launch_description():
    default_yaml = ""
    try:
        share = get_package_share_directory("plot2")
        default_yaml = os.path.join(share, "config", "plot2_params.yaml")
        if not os.path.isfile(default_yaml):
            default_yaml = ""
    except Exception:
        default_yaml = ""
    return launch.LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=default_yaml),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("odometry_topic", default_value="/EKFslam/odometry"),
            DeclareLaunchArgument("path_topic", default_value="/EKFslam/path"),
            DeclareLaunchArgument("landmarks_topic", default_value="/EKFslam/landmarks"),
            DeclareLaunchArgument("standard_image_topic", default_value=""),
            DeclareLaunchArgument("frame_topic", default_value="/vslam_replay/plot_frame"),
            DeclareLaunchArgument("gt_topic", default_value="/vslam_replay/plot_gt"),
            DeclareLaunchArgument("lslam_data_topic", default_value="/lslam_data_topic"),
            OpaqueFunction(function=_build),
        ]
    )
