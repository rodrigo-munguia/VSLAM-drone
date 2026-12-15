#!/usr/bin/env bash
set -euo pipefail
export PYTHONPATH="src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
out=${1:-/tmp/fw-a4c}
mkdir -p "$out"
profile=docs/contracts/examples/fw-forward.profile.json
rectangle=docs/contracts/examples/earth-rectangle.mission.json
straight=docs/vslam-fw-a3d/north-long.mission.json
fly() {
  local name=$1 mission=$2
  shift 2
  python3 -m webot_package.mission_runner --mission "$mission" --profile "$profile" \
    --configuration fw-default --mode fast --log "$out/$name.jsonl" "$@" > "$out/$name.console" 2>&1
}
calm_render=(--render --capture-at 12 --images "$out/images-calm")
wind=(--environment earth_aerial_a3d0_380_extended.wbt --disturbance fw-disturbance-moderate --disturbance-seed 42)
fly e0 "$rectangle" --no-rendering
fly e1 "$rectangle" --payload slam-rigid "${calm_render[@]}"
# Keep screenshots in separate directories.
fly e2 "$rectangle" --payload slam-ideal-stabilized --render --capture-at 12 --images "$out/images-ideal"
fly e3 "$straight" --payload slam-rigid "${wind[@]}" --no-rendering
fly e4 "$straight" --payload slam-stabilized "${wind[@]}" --render --capture-at 11.2 --images "$out/images-approximate"
