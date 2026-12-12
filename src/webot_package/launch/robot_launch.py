#!/usr/bin/env python3
# Copyright 1996-2023 Cyberbotics Ltd.
# Adapted for ROS 2 Jazzy / webots_ros2 R2025a.
#
# Stock WebotsController wraps:
#   webots-controller ... ros2 --ros-args -p robot_description:=...
# which expands to `ros2 run webots_ros2_driver driver`. That fails when
# ros-jazzy-ros2run is not installed (`ros2: invalid choice: 'run'`).
# This launch keeps the official webots-controller IPC setup but passes the
# driver executable path directly so `ros2 run` is not required.

"""Launch Webots Mavic-based webot_robot driver for the EKF-MonoSLAM experiment."""

import os

import launch
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch.substitutions.path_join_substitution import PathJoinSubstitution
from ament_index_python.packages import get_package_prefix, get_package_share_directory

def _sanitize_webots_path() -> str:
    """Prefer system + ROS tools over pixi shim directories on PATH."""
    base = ['/usr/bin', '/bin', '/opt/ros/jazzy/bin']
    for entry in os.environ.get('PATH', '').split(':'):
        if not entry or '/.pixi/envs/' in entry:
            continue
        if entry not in base:
            base.append(entry)
    return ':'.join(base)


def _sanitize_webots_pythonpath() -> str:
    """Drop foreign overlays (pixi, other workspaces) that shadow Jazzy rclpy."""
    skip_substrings = (
        '/.pixi/envs/',
        '/uav_accelerator/ros2_ws/install/',
    )
    parts: list[str] = []
    for entry in os.environ.get('PYTHONPATH', '').split(':'):
        if not entry or any(s in entry for s in skip_substrings):
            continue
        if entry not in parts:
            parts.append(entry)
    dist_pkgs = '/usr/lib/python3/dist-packages'
    if os.path.isdir(dist_pkgs) and dist_pkgs not in parts:
        parts.append(dist_pkgs)
    return ':'.join(parts)


_INSTALL_HINT = (
    'webots_ros2_driver is required for this launch file.\n'
    'Exact supported install on Ubuntu 24.04 + ROS 2 Jazzy:\n'
    '  wget https://github.com/cyberbotics/webots/releases/download/'
    'R2025a/webots_2025a_amd64.deb\n'
    '  sudo apt install ./webots_2025a_amd64.deb\n'
    '  sudo apt-get install ros-jazzy-webots-ros2\n'
    '  export WEBOTS_HOME=/usr/local/webots\n'
    'See docs/A6_webots_jazzy_bringup.md'
)


def generate_launch_description():
    try:
        from webots_ros2_driver.webots_launcher import WebotsLauncher
        from webots_ros2_driver.utils import controller_protocol, controller_ip_address
    except ImportError as exc:
        raise RuntimeError('{0}\n({1})'.format(_INSTALL_HINT, exc)) from exc

    # Pixi (or other shims) on PATH/PYTHONPATH shadow apt Python + rclpy and break
    # webots_ros2_driver embedded WebotsNode / ros2_supervisor.
    os.environ['PATH'] = _sanitize_webots_path()
    os.environ['PYTHONPATH'] = _sanitize_webots_pythonpath()
    driver_env_base = {
        'PATH': os.environ['PATH'],
        'PYTHONPATH': os.environ['PYTHONPATH'],
    }

    package_dir = get_package_share_directory('webot_package')
    world = LaunchConfiguration('world')
    robot_description_path = os.path.join(
        package_dir, 'resource', 'webot_robot.urdf')

    webots = WebotsLauncher(
        world=PathJoinSubstitution([package_dir, 'worlds', world]),
        ros2_supervisor=True,
        additional_env=driver_env_base,
    )

    driver_prefix = get_package_prefix('webots_ros2_driver')
    # WEBOTS_HOME must point at the system Webots install (Python API under
    # lib/controller/python). The ROS prefix only ships libController.so and
    # lacks Python bindings — WEBOTS_HOME=/opt/ros/jazzy breaks WebotsNode.
    system_webots = (os.environ.get('WEBOTS_HOME') or '/usr/local/webots').strip()
    if not os.path.isdir(os.path.join(system_webots, 'lib', 'controller', 'python')):
        raise RuntimeError(
            'WEBOTS_HOME must be a Webots install with lib/controller/python '
            f'(got {system_webots!r}). See docs/history/A6_webots_jazzy_bringup.md'
        )
    controller_lib_dir = os.path.join(driver_prefix, 'lib', 'controller')
    ld_path = os.environ.get('LD_LIBRARY_PATH', '')
    if os.path.isdir(controller_lib_dir):
        if controller_lib_dir not in ld_path.split(':'):
            ld_path = (
                controller_lib_dir + (':' + ld_path if ld_path else '')
            )
    webots_controller = os.path.join(
        get_package_share_directory('webots_ros2_driver'),
        'scripts',
        'webots-controller',
    )
    driver_exec = os.path.join(driver_prefix, 'lib', 'webots_ros2_driver', 'driver')

    protocol = controller_protocol()
    ip_address = controller_ip_address() if protocol == 'tcp' else ''
    cmd = [
        webots_controller,
        '--robot-name=webot_robot',
        '--protocol=' + protocol,
        '--port=1234',
    ]
    if ip_address:
        cmd.append('--ip-address=' + ip_address)
    # R5a production: traj XY/Z + tracker XY/Z (defaults in DeclareLaunchArgument).
    traj_v_max = LaunchConfiguration('traj_v_max')
    traj_v_max_xy = LaunchConfiguration('traj_v_max_xy')
    traj_v_max_z = LaunchConfiguration('traj_v_max_z')
    traj_a_max = LaunchConfiguration('traj_a_max')
    traj_j_max = LaunchConfiguration('traj_j_max')
    tracker_v_max_xy = LaunchConfiguration('tracker_v_max_xy')
    tracker_v_max_z = LaunchConfiguration('tracker_v_max_z')
    cmd.extend([
        driver_exec,
        '--ros-args',
        '-p',
        'robot_description:=' + robot_description_path,
        '-p',
        'use_sim_time:=true',
        '-p', ['traj_v_max:=', traj_v_max],
        '-p', ['traj_v_max_xy:=', traj_v_max_xy],
        '-p', ['traj_v_max_z:=', traj_v_max_z],
        '-p', ['traj_a_max:=', traj_a_max],
        '-p', ['traj_j_max:=', traj_j_max],
        '-p', ['tracker_v_max_xy:=', tracker_v_max_xy],
        '-p', ['tracker_v_max_z:=', tracker_v_max_z],
    ])

    webots_py = os.path.join(system_webots, 'lib', 'controller', 'python')

    def _driver_pythonpath() -> str:
        parts = [p for p in _sanitize_webots_pythonpath().split(':') if p]
        if os.path.isdir(webots_py) and webots_py not in parts:
            parts.insert(0, webots_py)
        return ':'.join(parts)
    # cwd must be writable: MavicDriver writes logfile_*.csv relative to cwd
    # unless WEBOT_DRIVER_LOG_DIR is set (driver resolves under ~/.ros/...).
    log_dir = os.path.join(os.path.expanduser('~'), '.ros', 'webot_package_logs')
    os.makedirs(log_dir, exist_ok=True)
    # Env mirrors launch args so MavicDriver (inner mavic_driver node) sees
    # overrides; CLI -p alone does not reach the plugin-created node.
    webot_robot_driver = ExecuteProcess(
        cmd=cmd,
        output='screen',
        name='webots_controller_webot_robot',
        respawn=True,
        cwd=log_dir,
        additional_env={
            **driver_env_base,
            'WEBOTS_HOME': system_webots,
            'LD_LIBRARY_PATH': ld_path,
            'PYTHONPATH': _driver_pythonpath(),
            'WEBOT_DRIVER_LOG_DIR': log_dir,
            'WEBOT_TRAJ_V_MAX': traj_v_max,
            'WEBOT_TRAJ_V_MAX_XY': traj_v_max_xy,
            'WEBOT_TRAJ_V_MAX_Z': traj_v_max_z,
            'WEBOT_TRAJ_A_MAX': traj_a_max,
            'WEBOT_TRAJ_J_MAX': traj_j_max,
            'WEBOT_TRACKER_V_MAX_XY': tracker_v_max_xy,
            'WEBOT_TRACKER_V_MAX_Z': tracker_v_max_z,
        },
    )

    path_env = _sanitize_webots_path()
    pythonpath_env = _sanitize_webots_pythonpath()
    return LaunchDescription([
        SetEnvironmentVariable('PATH', path_env),
        SetEnvironmentVariable('PYTHONPATH', pythonpath_env),
        DeclareLaunchArgument(
            'world',
            default_value='earth_aerial_a3d0_380_extended.wbt',
            description=(
                'World file under webot_package/worlds '
                '(default A3.1 extended; Zaca: zaca/zaca_aerial.wbt)'
            ),
        ),
        DeclareLaunchArgument(
            'traj_v_max',
            default_value='5.0',
            description='Legacy isotropic traj vmax [m/s]; prefer traj_v_max_xy/z',
        ),
        DeclareLaunchArgument(
            'traj_v_max_xy',
            default_value='5.0',
            description='A3g production traj XY vmax [m/s]; ≤0 inherits traj_v_max; prior 3.0 via flag',
        ),
        DeclareLaunchArgument(
            'traj_v_max_z',
            default_value='1.5',
            description='Production traj Z vmax [m/s]; ≤0 inherits traj_v_max',
        ),
        DeclareLaunchArgument(
            'traj_a_max',
            default_value='0.8',
            description='Trajectory amax [m/s²] (production 0.8)',
        ),
        DeclareLaunchArgument(
            'traj_j_max',
            default_value='2.0',
            description='Trajectory jmax [m/s³] (production 2.0)',
        ),
        DeclareLaunchArgument(
            'tracker_v_max_xy',
            default_value='5.5',
            description='Tracker horizontal v_sp sat [m/s] (A3g 5.5; prior 3.5 via flag)',
        ),
        DeclareLaunchArgument(
            'tracker_v_max_z',
            default_value='1.5',
            description='Tracker vertical v_sp sat [m/s] (production 1.5)',
        ),
        webots,
        webots._supervisor,
        # Large worlds (Zaca) need Webots IPC before the extern driver attaches.
        TimerAction(period=12.0, actions=[webot_robot_driver]),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=webots,
                on_exit=[launch.actions.EmitEvent(event=Shutdown())],
            )
        ),
    ])
