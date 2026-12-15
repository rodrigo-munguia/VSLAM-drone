#!/usr/bin/env bash
set -eo pipefail
out=${1:?pass a fresh output directory}
mkdir -p "$out"
out=$(realpath "$out")
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR="$out/ros-logs" ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-81}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
run() {
  local tag=$1 route=$2 profile=$3 config=$4 mount=$5
  shift 5
  python3 -m webot_package.mission_runner --mission "$route" --profile "$profile" \
    --configuration "$config" --mode fast --render --payload "$mount" --sensors slam-sensors-default \
    --log "$out/$tag.jsonl" --ros-payload --ros-bag "$out/$tag-bag" "$@" >"$out/$tag.console" 2>&1
}
fw=docs/vslam-mission-a4c/north-authority.mission.json
fp=docs/contracts/examples/fw-forward.profile.json
mc=docs/vslam-mission-a6b/mixed-resume.mission.json
mp=docs/vslam-mission-a5/tangent-5.profile.json
run e1 "$fw" "$fp" fw-default slam-rigid --imu-profile imu-ideal
run e2 "$fw" "$fp" fw-default slam-stabilized
run e3 "$mc" "$mp" mc-continuous slam-rigid --imu-profile imu-ideal
run e4 "$mc" "$mp" mc-continuous slam-stabilized
