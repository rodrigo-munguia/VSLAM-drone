#!/usr/bin/env bash
# Run one A8 comparative experiment: LocalSLAM+Plot2 observer + live oval capture.
# Usage: ATT=euler|quaternion PLATFORM=multirotor|fixed EXP_ID=QUAD-E ./run_one.sh
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
cd "$ROOT"
ATT="${ATT:?euler|quaternion}"
PLATFORM="${PLATFORM:?multirotor|fixed}"
EXP_ID="${EXP_ID:?experiment id}"
ENABLE_AT="${ENABLE_AT:-5}"
OUT="$ROOT/artifacts/experiments/lslam-quat-a8/${EXP_ID}"
mkdir -p "$OUT" "$OUT/ros-logs"
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR="$OUT/ros-logs"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((120 + RANDOM % 20))}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LSLAM_VISUAL_PROFILE=1
export LSLAM_VISUAL_PROFILE_PATH="$OUT/visual.csv"
export LSLAM_DYNAMIC_DIAG=1
export LSLAM_DYNAMIC_DIAG_PATH="$OUT/dynamic_diag.csv"
export LSLAM_ATTITUDE_REPRESENTATION="$ATT"
export WEBOTS_MODE="${WEBOTS_MODE:-fast}"
export PYTHONPATH="$ROOT/src/webot_package:${PYTHONPATH:-}"

{
  echo "exp_id=$EXP_ID"
  echo "attitude=$ATT"
  echo "platform=$PLATFORM"
  echo "enable_at=$ENABLE_AT"
  echo "ros_domain=$ROS_DOMAIN_ID"
  echo "world=earth_aerial.wbt"
  echo "mission=earth-rectangle"
  echo "payload=slam-rigid"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
} | tee "$OUT/run_meta.txt"

marker="$OUT/events.ready"
rm -f "$marker"
"$(ros2 pkg prefix rclcpp_components)/lib/rclcpp_components/component_container_mt" \
  >"$OUT/components.log" 2>&1 &
container=$!

python3 docs/evidence/lslam-quat-a8/observe_a8.py "$OUT/events.jsonl" \
  --enable-at "$ENABLE_AT" --standard-images \
  --attitude-representation "$ATT" \
  >"$OUT/observer.log" 2>&1 &
observer=$!

cleanup() {
  kill -INT "$observer" "$container" 2>/dev/null || true
  sleep 2
  kill -TERM "$observer" "$container" 2>/dev/null || true
  sleep 1
  kill -KILL "$observer" "$container" 2>/dev/null || true
  wait "$observer" "$container" 2>/dev/null || true
}
trap cleanup EXIT

for ((i=0; i<180; i++)); do
  [[ -f "$marker" ]] && break
  kill -0 "$observer" || { echo "observer died"; tail -50 "$OUT/observer.log"; exit 1; }
  sleep 0.25
done
[[ -f "$marker" ]] || { echo "observer not ready"; tail -80 "$OUT/observer.log"; exit 1; }
echo "observer_ready" | tee -a "$OUT/run_meta.txt"

bash docs/evidence/lslam-quat-a8/capture_oval.sh "$OUT/dataset" "$PLATFORM"
echo "mission_done utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)" | tee -a "$OUT/run_meta.txt"
sleep 5
mkdir -p "$ROOT/docs/evidence/lslam-quat-a8/screenshots"
if command -v import >/dev/null 2>&1; then
  import -window 'SLAM output' "$ROOT/docs/evidence/lslam-quat-a8/screenshots/${EXP_ID}_plot2.png" \
    2>"$OUT/screenshot.err" || \
  import -window root "$ROOT/docs/evidence/lslam-quat-a8/screenshots/${EXP_ID}_desktop.png" \
    2>>"$OUT/screenshot.err" || true
fi
