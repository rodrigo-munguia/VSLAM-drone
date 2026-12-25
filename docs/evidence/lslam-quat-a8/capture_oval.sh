#!/usr/bin/env bash
# Live Earth continuous oval (earth-rectangle rounded waypoints) + rigid payload ROS.
# Arg1: output directory  Arg2: platform multirotor|fixed
set -eo pipefail
out=${1:?output directory}
platform=${2:-multirotor}
mkdir -p "$out"
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR="${ROS_LOG_DIR:-$out/ros-logs}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-110}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1

MISSION=docs/contracts/examples/earth-rectangle.mission.json
ENV=earth_aerial.wbt
MODE="${WEBOTS_MODE:-fast}"

if [[ "$platform" == "fixed" || "$platform" == "fixed_wing" ]]; then
  PROFILE=docs/contracts/examples/fw-forward.profile.json
  CONFIG=fw-default
  EXTRA=(--configuration "$CONFIG")
else
  PROFILE=docs/fixtures/vslam-mission-a5/tangent-5.profile.json
  CONFIG=mc-continuous
  EXTRA=(--executor velocity --configuration "$CONFIG")
fi

python3 -m webot_package.mission_runner \
  --mission "$MISSION" \
  --profile "$PROFILE" \
  "${EXTRA[@]}" \
  --environment "$ENV" \
  --mode "$MODE" --render \
  --payload slam-rigid \
  --sensors slam-sensors-default \
  --ros-payload \
  --ros-bag "$out/payload-bag" \
  --log "$out/flight.jsonl" \
  2>&1 | tee "$out/mission_runner.log"
