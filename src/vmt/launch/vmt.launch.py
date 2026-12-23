"""Launch vmt_node against an already-running compatible payload stack.

Requires a navigation-enabled unified payload profile (slam-sensors-nav or
equivalent) publishing AHRS orientation, split XY/altitude, image, CameraInfo,
and static TF. Does not start Webots or the payload adapter.

Examples:
  ros2 launch vmt vmt.launch.py
  ros2 launch vmt vmt.launch.py use_sim_time:=true
  ros2 launch vmt vmt.launch.py params_file:=/path/to/custom.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('vmt'), 'config', 'vmt_dev_params.yaml')

    declared = [
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='VMT parameter YAML (default: installed vmt_dev_params.yaml).'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use /clock (Webots / bag). Default true for development.'),
        DeclareLaunchArgument(
            'log_level', default_value='info', description='RCLCPP log level.'),
    ]

    node = Node(
        package='vmt',
        executable='vmt_node',
        name='vmt_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
        arguments=['--ros-args', '--log-level',
                   LaunchConfiguration('log_level')],
    )
    return LaunchDescription(declared + [node])
