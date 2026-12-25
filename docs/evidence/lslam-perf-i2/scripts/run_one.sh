#!/usr/bin/env bash
# PERF-I2: one operational experiment — same V2 LocalSLAM, selectable BLAS backend.
# Env: BACKEND=b0|b1 PLATFORM=multirotor|fixed EXP_ID=QUAD-B0
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
cd "$ROOT"
BACKEND="${BACKEND:?b0|b1}"
PLATFORM="${PLATFORM:?multirotor|fixed}"
EXP_ID="${EXP_ID:?experiment id}"
ATT="${ATT:-quaternion}"
ENABLE_AT="${ENABLE_AT:-5}"
OUT="$ROOT/artifacts/experiments/lslam-perf-i2/${EXP_ID}"
mkdir -p "$OUT" "$OUT/ros-logs"
INSTALL="$ROOT/artifacts/tmp/lslam-perf-i2/install/localslam"
[[ -d "$INSTALL" ]] || { echo "missing install $INSTALL — build first"; exit 1; }
OBLIB="$ROOT/artifacts/tmp/lslam-perf-i2/openblas-prefix/usr/lib/x86_64-linux-gnu/openblas-pthread"

source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export AMENT_PREFIX_PATH="$INSTALL:${AMENT_PREFIX_PATH:-}"
# Strip any prior OpenBLAS path so B0 cannot accidentally inherit B1 isolation.
_clean_ld() {
  echo "${1:-}" | tr ':' '\n' | grep -v 'openblas' | paste -sd: -
}
export LD_LIBRARY_PATH="$INSTALL/lib:$(_clean_ld "${LD_LIBRARY_PATH:-}")"
if [[ "$BACKEND" == "b1" ]]; then
  export LD_LIBRARY_PATH="$OBLIB:$LD_LIBRARY_PATH"
  export OPENBLAS_NUM_THREADS=1
  export GOTO_NUM_THREADS=1
  export OMP_NUM_THREADS=1
else
  unset OPENBLAS_NUM_THREADS GOTO_NUM_THREADS || true
  # Keep OMP_NUM_THREADS=1 for OpenCV parity with I1c
  export OMP_NUM_THREADS=1
fi

export ROS_LOG_DIR="$OUT/ros-logs"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((140 + RANDOM % 20))}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LSLAM_VISUAL_PROFILE=1
export LSLAM_VISUAL_PROFILE_PATH="$OUT/visual.csv"
export LSLAM_DYNAMIC_DIAG=1
export LSLAM_DYNAMIC_DIAG_PATH="$OUT/dynamic_diag.csv"
export LSLAM_STAGE_PROFILE=1
export LSLAM_STAGE_PROFILE_PATH="$OUT/stage_profile.csv"
export LSLAM_ATTITUDE_REPRESENTATION="$ATT"
export WEBOTS_MODE="${WEBOTS_MODE:-fast}"
export PYTHONPATH="$ROOT/src/webot_package:${PYTHONPATH:-}"
export OPENCV_NUM_THREADS="${OPENCV_NUM_THREADS:-1}"

{
  echo "exp_id=$EXP_ID"
  echo "backend=$BACKEND"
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
  echo "OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-unset}"
  echo "LD_LIBRARY_PATH_head=$(echo "$LD_LIBRARY_PATH" | cut -d: -f1-3)"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "cpu_model=$(lscpu | awk -F: '/Model name/{gsub(/^ +/,"",$2); print $2; exit}')"
  echo "loadavg=$(cut -d' ' -f1-3 /proc/loadavg)"
  echo "blas_alt=$(readlink -f /usr/lib/x86_64-linux-gnu/libblas.so.3)"
} | tee "$OUT/run_meta.txt"

marker="$OUT/events.ready"
rm -f "$marker" "$OUT/visual.csv" "$OUT/dynamic_diag.csv" "$OUT/stage_profile.csv"
"$(ros2 pkg prefix rclcpp_components)/lib/rclcpp_components/component_container_mt" \
  >"$OUT/components.log" 2>&1 &
container=$!

# Reuse I1c observer (Plot2 disabled)
python3 docs/evidence/lslam-perf-i1c/scripts/observe_i1c.py "$OUT/events.jsonl" \
  --enable-at "$ENABLE_AT" --standard-images \
  --attitude-representation "$ATT" \
  >"$OUT/observer.log" 2>&1 &
observer=$!

cleanup() {
  # Capture runtime maps from container before kill
  if kill -0 "$container" 2>/dev/null; then
    grep -aE 'libblas|liblapack|libopenblas|openblas' "/proc/$container/maps" \
      >"$OUT/proc_maps_blas.txt" 2>/dev/null || true
    # Also check child processes
    for cpid in $(pgrep -P "$container" 2>/dev/null); do
      grep -aE 'libblas|liblapack|libopenblas|openblas' "/proc/$cpid/maps" \
        >>"$OUT/proc_maps_blas.txt" 2>/dev/null || true
    done
    # RSS
    ps -o pid,rss,cmd -p "$container" >"$OUT/ps_container.txt" 2>/dev/null || true
  fi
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
grep -a "Attitude_representation\|quaternion_ready\|localslam_component" "$OUT/components.log" \
  | head -20 | tee -a "$OUT/run_meta.txt" || true

# Sample maps mid-run after components load
sleep 5
if kill -0 "$container" 2>/dev/null; then
  grep -aE 'libblas|liblapack|libopenblas|openblas' "/proc/$container/maps" \
    >"$OUT/proc_maps_blas_mid.txt" 2>/dev/null || true
  for cpid in $(pgrep -P "$container" 2>/dev/null); do
    echo "--- child $cpid ---" >>"$OUT/proc_maps_blas_mid.txt"
    grep -aE 'libblas|liblapack|libopenblas|openblas' "/proc/$cpid/maps" \
      >>"$OUT/proc_maps_blas_mid.txt" 2>/dev/null || true
  done
fi

# CPU accounting via /proc
/usr/bin/time -v -o "$OUT/time.txt" \
  bash docs/evidence/lslam-quat-a8/capture_oval.sh "$OUT/dataset" "$PLATFORM" \
  || true
# capture_oval is the mission; time the mission shell. Also record wall.
echo "mission_done utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)" | tee -a "$OUT/run_meta.txt"
sleep 3
