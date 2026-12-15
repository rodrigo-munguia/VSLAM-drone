"""Native Webots entry point for the opt-in A4a controller."""

import os
from controller import Robot, Supervisor
from webot_package.multirotor_webots import run_controller

run_controller(Supervisor() if os.environ.get("MC_SLAM_PAYLOAD") == "1" else Robot())
