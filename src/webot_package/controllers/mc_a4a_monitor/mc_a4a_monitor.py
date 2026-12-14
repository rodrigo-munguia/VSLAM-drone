"""Independent simulator-side exit guard. This supervisor never sets aircraft fields."""

from controller import Supervisor
from webot_package.multirotor_webots import run_monitor

run_monitor(Supervisor())
