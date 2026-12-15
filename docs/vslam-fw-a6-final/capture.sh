#!/usr/bin/env bash
set -eo pipefail
out=${1:?output directory}
case "${2:?rigid or stabilized}" in
  rigid) mount=slam-rigid ;;
  stabilized) mount=slam-stabilized ;;
  *) exit 2 ;;
esac
shift 2
mkdir -p "$out"
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR="$out/ros-logs" ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-119}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
python3 -m webot_package.mission_runner \
  --mission docs/vslam-fw-a6-final/mission.json \
  --profile docs/contracts/examples/fw-forward.profile.json --configuration fw-default \
  --environment earth_aerial_a3d0_380_extended.wbt --mode "${WEBOTS_MODE:-fast}" --render \
  --disturbance docs/vslam-fw-a6-final/disturbance.json --disturbance-seed 42 \
  --payload "$mount" --sensors slam-sensors-default --imu-seed 42 --ros-payload \
  --ros-bag "$out/flight-bag" --log "$out/flight.jsonl" "$@"
