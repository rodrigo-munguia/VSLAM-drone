"""Launch the NAM ROS 2 adapter (NAM-A2a.6c).

Loads share/nam/config/nam_params.yaml (operational + adapter parameters).
Parameters are immutable at runtime; restart the node to change them.

Examples:
  ros2 launch nam nam.launch.py
  ros2 launch nam nam.launch.py use_sim_time:=true
  ros2 launch nam nam.launch.py params_file:=/path/to/custom.yaml \
      odometry_topic:=/nam/odom_remapped
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('nam'), 'config', 'nam_params.yaml')

    # Optional remappings: empty string = no remap.
    remap_args = {
        'attitude_topic': '/payload/imu',
        'position_xy_topic': '/EKFslam/external_position_xy',
        'odometry_topic': '/nam/odometry',
        'cam_image_topic': '/payload/image',
        'cam_info_topic': '/payload/camera_info',
        'diagnostic_image_topic': '/nam/diagnostic_image',
    }

    declared = [
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='NAM parameter YAML (default: installed nam_params.yaml).'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock (simulation / bag replay) as ROS time.'),
        DeclareLaunchArgument(
            'log_level', default_value='info', description='RCLCPP log level.'),
    ]
    for name, default in remap_args.items():
        declared.append(DeclareLaunchArgument(
            name, default_value=default,
            description=f'Remap target for {name} (default = YAML topic, no-op).'))

    # Remap only when the launch argument differs from the YAML default; the
    # node's topics are absolute names so remap rules use those names.
    def _remaps():
        return [
            (default, LaunchConfiguration(name))
            for name, default in remap_args.items()
        ]

    node = Node(
        package='nam',
        executable='nam_node',
        name='nam_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
        remappings=_remaps(),
        arguments=['--ros-args', '--log-level',
                   LaunchConfiguration('log_level')],
    )
    return LaunchDescription(declared + [node])
