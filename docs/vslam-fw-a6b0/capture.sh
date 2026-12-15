#!/usr/bin/env bash
set -eo pipefail
out=${1:?fresh output directory}
mkdir -p "$out"
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR="$out/ros-logs" ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-101}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
python3 -m webot_package.mission_runner \
  --mission docs/vslam-fw-a6b0/cruise.mission.json \
  --profile docs/contracts/examples/fw-forward.profile.json --configuration fw-default \
  --environment earth_aerial_a3d0_380_extended.wbt --mode "${WEBOTS_MODE:-fast}" --render \
  --payload slam-rigid --sensors slam-sensors-default --ros-payload \
  --ros-bag "$out/cruise-bag" --log "$out/cruise.jsonl"
