#!/usr/bin/env bash
# PERF-I1c: run one operational experiment with a selected LocalSLAM variant install.
# Env: VARIANT=v0|v1|v2 PLATFORM=multirotor|fixed EXP_ID=QUAD-V0
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
cd "$ROOT"
VARIANT="${VARIANT:?v0|v1|v2}"
PLATFORM="${PLATFORM:?multirotor|fixed}"
EXP_ID="${EXP_ID:?experiment id}"
ATT="${ATT:-quaternion}"
ENABLE_AT="${ENABLE_AT:-5}"
OUT="$ROOT/artifacts/experiments/lslam-perf-i1c/${EXP_ID}"
mkdir -p "$OUT" "$OUT/ros-logs"
INSTALL="$ROOT/artifacts/tmp/lslam-perf-i1c/install-${VARIANT}/localslam"
[[ -d "$INSTALL" ]] || { echo "missing install $INSTALL"; exit 1; }

source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
# Overlay variant LocalSLAM ahead of default install
export AMENT_PREFIX_PATH="$INSTALL:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$INSTALL/lib:${LD_LIBRARY_PATH:-}"
export ROS_LOG_DIR="$OUT/ros-logs"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((130 + RANDOM % 20))}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LSLAM_VISUAL_PROFILE=1
export LSLAM_VISUAL_PROFILE_PATH="$OUT/visual.csv"
export LSLAM_DYNAMIC_DIAG=1
export LSLAM_DYNAMIC_DIAG_PATH="$OUT/dynamic_diag.csv"
export LSLAM_ATTITUDE_REPRESENTATION="$ATT"
export WEBOTS_MODE="${WEBOTS_MODE:-fast}"
export PYTHONPATH="$ROOT/src/webot_package:${PYTHONPATH:-}"
# Prefer not rendering Plot2; mission still needs --render for camera
export OPENCV_NUM_THREADS="${OPENCV_NUM_THREADS:-1}"

{
  echo "exp_id=$EXP_ID"
  echo "variant=$VARIANT"
  echo "attitude=$ATT"
  echo "platform=$PLATFORM"
  echo "enable_at=$ENABLE_AT"
  echo "ros_domain=$ROS_DOMAIN_ID"
  echo "world=earth_aerial.wbt"
  echo "mission=earth-rectangle"
  echo "payload=slam-rigid"
  echo "plot2=disabled"
  echo "install=$INSTALL"
  echo "lib_sha=$(sha256sum "$INSTALL/lib/liblocalslam_component.so" | awk '{print $1}')"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "cpu_model=$(lscpu | awk -F: '/Model name/{gsub(/^ +/,"",$2); print $2; exit}')"
  echo "loadavg=$(cut -d' ' -f1-3 /proc/loadavg)"
} | tee "$OUT/run_meta.txt"

marker="$OUT/events.ready"
rm -f "$marker" "$OUT/visual.csv" "$OUT/dynamic_diag.csv"
"$(ros2 pkg prefix rclcpp_components)/lib/rclcpp_components/component_container_mt" \
  >"$OUT/components.log" 2>&1 &
container=$!

python3 docs/evidence/lslam-perf-i1c/scripts/observe_i1c.py "$OUT/events.jsonl" \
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
# Confirm which library is mapped
grep -a "Attitude_representation\|quaternion_ready\|localslam_component" "$OUT/components.log" | head -20 | tee -a "$OUT/run_meta.txt" || true

bash docs/evidence/lslam-quat-a8/capture_oval.sh "$OUT/dataset" "$PLATFORM"
echo "mission_done utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)" | tee -a "$OUT/run_meta.txt"
sleep 3
