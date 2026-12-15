#!/usr/bin/env bash
set -euo pipefail
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
out=${1:-/tmp/fw-a5a}
mkdir -p "$out"
run() {
  local tag=$1 route=$2 payload=$3
  shift 3
  time python3 -m webot_package.mission_runner --mission "$route" \
    --profile docs/contracts/examples/fw-forward.profile.json --mode fast --render \
    --payload "$payload" --sensors slam-sensors-default --log "$out/$tag.jsonl" "$@" >"$out/$tag.console" 2>&1
}
short=docs/vslam-mission-a4c/north-authority.mission.json
long=docs/vslam-fw-a3d/north-long.mission.json
wind=(--environment earth_aerial_a3d0_380_extended.wbt --disturbance fw-disturbance-moderate --disturbance-seed 42)
run e1 "$short" slam-rigid --imu-profile imu-ideal
run e2 "$long" slam-rigid "${wind[@]}"
run e3 "$long" slam-stabilized "${wind[@]}"
