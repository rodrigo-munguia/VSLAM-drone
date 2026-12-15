#!/usr/bin/env bash
set -eo pipefail
out=${1:?pass a campaign output directory}
tag=${2:?pass the run identifier}
source /opt/ros/jazzy/setup.bash
export ROS_LOG_DIR="$out/replay-logs" ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-83}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="$PWD/src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
result="$out/$tag-replay.json"
if [[ -e "$result" || -e "$out/$tag-replay.ready" ]]; then
  printf 'Replay output already exists for %s\n' "$tag" >&2
  exit 1
fi
python3 tools/analysis/validate_payload_ros.py "$out" "$result" --listen "$out/$tag-bag" --timeout 100 &
listener=$!
trap 'kill "$listener" 2>/dev/null || true' EXIT
for ((i=0; i<120; i++)); do
  [[ -e "$out/$tag-replay.ready" ]] && break
  kill -0 "$listener"
  sleep .25
done
[[ -e "$out/$tag-replay.ready" ]]
ros2 bag play "$out/$tag-bag" --delay 2 --rate 1.5
wait "$listener"
