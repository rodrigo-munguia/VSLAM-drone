#!/usr/bin/env bash
# LSLAM-COMPUTE-A2: rect100 OpenCV thread ablation (R0 default, R1 single-thread via LD_PRELOAD).
# Usage: lslam_compute_a2_run.sh <a2-r0-opencv-default|a2-r1-opencv-1thread>
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUN_ID="${1:?run id required: a2-r0-opencv-default or a2-r1-opencv-1thread}"
EVID_ROOT="${LSLAM_COMPUTE_A2_EVID:-$ROOT/docs/evidence/lslam_compute_a2}"
OUT="$EVID_ROOT/raw/${RUN_ID}"
mkdir -p "$OUT"
: > "$OUT/launch_mission.log"
STOP_FILE="/tmp/lslam_compute_a2_recorder_stop"
rm -f "$STOP_FILE"

PLAN="$ROOT/config/missions/legacy/control_plan_lslam_dyn_a3_rect100.txt"
WORLD="${LSLAM_COMPUTE_A2_WORLD:-earth_aerial_a3d0_380_extended.wbt}"
VIEWER="${LSLAM_COMPUTE_A2_VIEWER:-none}"
PARAMS="${LSLAM_COMPUTE_A2_PARAMS:-$ROOT/config/quad_params_no_velocity_tfa300l.yaml}"
PRELOAD_SO="$ROOT/tools/analysis/lslam_compute_a2_opencv_setnumthreads_preload.so"
PROBE_BIN="$ROOT/tools/analysis/lslam_compute_a2_opencv_thread_probe"

TIME_JSON="$OUT/time_diag_summary.json"
PROC_CSV="$OUT/proc_samples.csv"
PIDSTAT_CSV="$OUT/pidstat_threads.csv"
rm -f /tmp/lslam_time_diag_summary.json

export LSLAM_TIME_DIAG=1
export LSLAM_TIME_DIAG_SUMMARY_PATH="$TIME_JSON"
unset LSLAM_DYNAMIC_DIAG || true

# --- thread mechanism for this run ---
unset LD_PRELOAD OPENCV_NUM_THREADS TBB_NUM_THREADS || true
MECH="production_default_opencv_pool"
if [[ "$RUN_ID" == "a2-r1-opencv-1thread" ]]; then
  if [[ ! -f "$PRELOAD_SO" ]]; then
    g++ -std=c++17 -O2 -shared -fPIC \
      "$ROOT/tools/analysis/lslam_compute_a2_opencv_setnumthreads_preload.cpp" \
      -o "$PRELOAD_SO" $(pkg-config --cflags --libs opencv4)
  fi
  export LD_PRELOAD="$PRELOAD_SO"
  MECH="LD_PRELOAD_cv_setNumThreads_1"
fi

{
  echo "series=LSLAM-COMPUTE-A2"
  echo "run_id=${RUN_ID}"
  echo "opencv_threads_mechanism=${MECH}"
  echo "LD_PRELOAD=${LD_PRELOAD:-}"
  echo "plan=${PLAN}"
  echo "params=${PARAMS}"
  echo "world=${WORLD}"
  echo "globalslam=false"
  echo "viewer=${VIEWER}"
  echo "Max_freq_output=33 (yaml)"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "git_head=$(cd "$ROOT" && git rev-parse HEAD 2>/dev/null || echo unknown)"
} | tee "$OUT/run_meta.txt"

if [[ -x "$PROBE_BIN" ]]; then
  {
    echo "# probe without LD_PRELOAD"
    env -u LD_PRELOAD "$PROBE_BIN" || true
    echo "# probe with run LD_PRELOAD"
    "$PROBE_BIN" || true
  } > "$OUT/opencv_thread_probe_at_run.txt" 2>&1
fi

WALL_START=$(date +%s)
WALL_T0=$WALL_START

read_stat() {
  local pid=$1
  awk '{print $14,$15}' "/proc/$pid/stat" 2>/dev/null || echo "0 0"
}
PROC_CLOCK=$(getconf CLK_TCK)
echo "proc_clock_hz=${PROC_CLOCK}" >> "$OUT/run_meta.txt"

(
  cd "$ROOT"
  ./launch/stacks/webots_quad_laser.sh --world "$WORLD" \
    --params-file "$PARAMS" \
    --viewer "$VIEWER" \
    --no-keyboard \
    --traj-v-max-xy 5.0 \
    --tracker-v-max-xy 5.5 \
    --globalslam false \
    --auto-start-plan false \
    --control-plan "$PLAN" \
    > "$OUT/launch_mission.log" 2>&1
) &
LAUNCH_PID=$!
echo "launch_pid=${LAUNCH_PID}" >> "$OUT/run_meta.txt"

set +u
source /opt/ros/jazzy/setup.bash 2>/dev/null || true
source "$ROOT/install/setup.bash" 2>/dev/null || true
set -u

python3 "$ROOT/tools/analysis/lslam_time_a2_sample_proc.py" \
  --out "$PROC_CSV" --stop-file "$STOP_FILE" --interval 2.0 \
  > "$OUT/proc_sampler.log" 2>&1 &
PROC_PID=$!

chmod +x "$ROOT/tools/analysis/lslam_compute_a2_pidstat.sh"
"$ROOT/tools/analysis/lslam_compute_a2_pidstat.sh" "$PIDSTAT_CSV" "$STOP_FILE" 2 \
  > "$OUT/pidstat.log" 2>&1 &
PIDSTAT_PID=$!

CONTAINER_PID=""
STAT_UTIME0=0
STAT_STIME0=0
ACTIVE_MIN=""
ACTIVE_MAX=""

for i in $(seq 1 300); do
  if ros2 topic list 2>/dev/null | grep -qx /odometry; then break; fi
  sleep 1
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    tail -80 "$OUT/launch_mission.log" >&2
    exit 1
  fi
done

for _j in $(seq 1 180); do
  if ros2 service list 2>/dev/null | grep -q '^/webot_service$'; then
    sleep 3
    ros2 service call /control_run_service interfaces/srv/SimpleServ "{cmd: 114}" \
      >> "$OUT/plan_start.log" 2>&1 || true
    CONTAINER_PID=$(pgrep -f 'component_container.*quad_experiment' | head -1 || true)
    if [[ -n "$CONTAINER_PID" ]]; then
      read -r STAT_UTIME0 STAT_STIME0 <<< "$(read_stat "$CONTAINER_PID")"
      ACTIVE_MIN=$(python3 -c "import time; print(time.time()-float('$WALL_T0'))")
      echo "mission_active_wall_t_min=${ACTIVE_MIN}" >> "$OUT/run_meta.txt"
      echo "container_pid_at_active=${CONTAINER_PID}" >> "$OUT/run_meta.txt"
      break
    fi
  fi
  sleep 1
done

python3 "$ROOT/tools/analysis/a3c_record_trajectories.py" \
  --out-dir "$OUT" --max-sec 7200 --stop-file "$STOP_FILE" \
  > "$OUT/recorder.log" 2>&1 &
REC_PID=$!

DONE=0
for i in $(seq 1 5400); do
  if rg -q "no more commands to execute" "$OUT/launch_mission.log" 2>/dev/null; then
    DONE=1
    break
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then break; fi
  sleep 1
done

sleep 5
ACTIVE_MAX=$(python3 -c "import time; print(time.time()-float('$WALL_T0'))")
echo "mission_active_wall_t_max=${ACTIVE_MAX}" >> "$OUT/run_meta.txt"

CONTAINER_PID=$(pgrep -f 'component_container.*quad_experiment' | head -1 || true)
if [[ -n "$CONTAINER_PID" ]]; then
  read -r STAT_UTIME1 STAT_STIME1 <<< "$(read_stat "$CONTAINER_PID")"
  echo "proc_stat_delta=utime_delta=$((STAT_UTIME1-STAT_UTIME0))|stime_delta=$((STAT_STIME1-STAT_STIME0))" \
    >> "$OUT/run_meta.txt"
fi

touch "$STOP_FILE"
wait "$REC_PID" 2>/dev/null || true
wait "$PROC_PID" 2>/dev/null || true
wait "$PIDSTAT_PID" 2>/dev/null || true

pkill -TERM -f 'webots-bin|component_container.*quad_experiment|robot_launch.py|quad_experiment.launch' 2>/dev/null || true
sleep 3
pkill -KILL -f 'webots-bin|component_container.*quad_experiment' 2>/dev/null || true
wait "$LAUNCH_PID" 2>/dev/null || true

WALL_SEC=$(($(date +%s) - WALL_START))

if [[ -f /tmp/lslam_time_diag_summary.json && ! -f "$TIME_JSON" ]]; then
  cp -a /tmp/lslam_time_diag_summary.json "$TIME_JSON"
fi

python3 "$ROOT/tools/analysis/a3c_analyze_ate.py" --run-dir "$OUT" \
  > "$OUT/ate_summary.txt" 2>&1 || true

{
  echo "finished_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "mission_done_marker=${DONE}"
  echo "wall_clock_sec=${WALL_SEC}"
} | tee -a "$OUT/run_meta.txt"

echo "COMPUTE-A2 ${RUN_ID} done=${DONE} wall_s=${WALL_SEC} out=${OUT}"