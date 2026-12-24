"""Launch VMT node with the Webots benchmark parameter overlay.

Does not start Webots, the payload adapter, LocalSLAM, GlobalSLAM, or NAM.
Use launch/stacks/webots_vmt_benchmark.sh for the integrated stack.

Examples:
  ros2 launch vmt vmt_benchmark.launch.py
  ros2 launch vmt vmt_benchmark.launch.py use_sim_time:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('vmt')
    default_params = os.path.join(share, 'config', 'vmt_benchmark_params.yaml')

    declared = [
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='VMT benchmark parameter YAML.'),
        DeclareLaunchArgument(
            'overlay_params_file',
            default_value=LaunchConfiguration('params_file'),
            description='Optional YAML loaded after params_file, e.g. '
                        'vmt_noisy_nav_overlay.yaml (default: no change).'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use /clock (Webots).'),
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
            LaunchConfiguration('overlay_params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
        arguments=['--ros-args', '--log-level',
                   LaunchConfiguration('log_level')],
    )
    return LaunchDescription(declared + [node])
