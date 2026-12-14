"""Native Webots entry point for the opt-in A4a controller."""

from controller import Robot
from webot_package.multirotor_webots import run_controller

run_controller(Robot())
