#!/usr/bin/env bash
set -eo pipefail
out=${1:?fresh dataset directory}
platform=${2:-both}
mkdir -p "$out"
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR="$out/ros-logs" ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-93}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
run() {
    python3 -m webot_package.mission_runner --mission "$2" --profile "$3" --configuration "$4" \
        --mode fast --render --payload slam-rigid --sensors slam-sensors-default \
        --ros-payload --ros-bag "$out/$1-bag" --log "$out/$1.jsonl" >"$out/$1.console" 2>&1
}
if [[ "$platform" == both || "$platform" == fixed ]]; then
    run fixed docs/vslam-mission-a4c/north-authority.mission.json docs/contracts/examples/fw-forward.profile.json fw-default
fi
if [[ "$platform" == both || "$platform" == multirotor ]]; then
    run multirotor docs/vslam-mission-a6b/mixed-resume.mission.json docs/vslam-mission-a5/tangent-5.profile.json mc-continuous
fi
