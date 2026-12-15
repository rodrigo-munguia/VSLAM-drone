#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
out=${1:-/tmp/fw-a5c}
mkdir -p "$out"
run() {
  local n=$1 route=$2 profile=$3
  shift 3
  python3 -m webot_package.mission_runner --mission "$route" --profile "$profile" \
    --configuration mc-continuous --mode fast --log "$out/$n.jsonl" "$@" > "$out/$n.console" 2>&1
}
mixed=docs/vslam-mission-a6b/mixed-resume.mission.json
profile=docs/vslam-mission-a5/tangent-5.profile.json
if [[ ! -s "$out/e0.jsonl" ]]; then
  run e0 "$mixed" "$profile" --no-rendering
fi
run e1 "$mixed" "$profile" --render --payload slam-rigid --sensors slam-sensors-default --imu-profile imu-ideal
run e2 "$mixed" "$profile" --render --payload slam-stabilized --sensors slam-sensors-default --imu-profile imu-ideal
run e3 docs/vslam-mission-a4e/left30-two-laps.mission.json "$profile" --render --payload slam-stabilized --sensors slam-sensors-default
