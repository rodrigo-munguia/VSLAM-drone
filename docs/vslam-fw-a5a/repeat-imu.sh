#!/usr/bin/env bash
set -euo pipefail
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
out=${1:-/tmp/fw-a5a-final}
mkdir -p "$out"
for tag in default explicit; do
  options=()
  if [[ $tag == explicit ]]; then options+=(--imu-profile imu-mems-nominal); fi
  python3 -m webot_package.mission_runner --mission docs/vslam-mission-a4c/north-authority.mission.json \
    --profile docs/contracts/examples/fw-forward.profile.json --mode fast --no-rendering \
    --payload slam-rigid --sensors slam-sensors-inertial-only --log "$out/$tag.jsonl" "${options[@]}" \
    >"$out/$tag.console" 2>&1
done
