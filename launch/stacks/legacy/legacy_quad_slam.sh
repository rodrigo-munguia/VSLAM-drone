#!/bin/bash
# LEGACY integrated launch (historical). Prefer:
#   ./launch/stacks/webots_quad_laser.sh
# or ./launch/stacks/webots_quad_integrated.sh
#
# Known limitations: uses gnome-terminal; depends on repo-root install/ overlay;
# launches launch/components/quad_slam.launch.py (cwd-sensitive composition).
# Not covered by current smoke validation.

set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$ROOT"

gnome-terminal -- bash -c ". install/setup.bash;ros2 launch webot_package robot_launch.py"
gnome-terminal -- bash -c ". install/setup.bash;ros2 run keyboard keyboard_node"

. install/setup.bash
ros2 launch launch/components/quad_slam.launch.py
