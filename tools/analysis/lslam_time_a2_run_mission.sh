#!/usr/bin/env bash
# LSLAM-TIME-A2 mission runner (LocalSLAM-only, TIME-B0 diagnostics).
# Usage: lslam_time_a2_run_mission.sh <run_id> <control_plan_rel_or_abs>
# Env:
#   LSLAM_TIME_DIAG=1|0 (default 1)
#   LSLAM_TIME_A2_VISUAL_PROFILE=1 (optional LSLAM_VISUAL_PROFILE)
#   LSLAM_TIME_A2_CONTENTION=none|taskset|stress (default none)
#   LSLAM_TIME_A2_PARAMS (default config/quad_params_no_velocity_tfa300l.yaml)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUN_ID="${1:?run_id}"
PLAN_IN="${2:?control plan}"
EVID_ROOT="${LSLAM_TIME_A2_EVID:-$ROOT/docs/evidence/lslam_time_a2}"
OUT="$EVID_ROOT/raw/${RUN_ID}"
mkdir -p "$OUT"
: > "$OUT/launch_mission.log"
rm -f /tmp/lslam_time_a2_recorder_stop

if [[ "$PLAN_IN" = /* ]]; then
  PLAN="$PLAN_IN"
else
  PLAN="$ROOT/$PLAN_IN"
fi
if [[ ! -f "$PLAN" ]]; then
  echo "error: plan not found: $PLAN" >&2
  exit 1
fi

PARAMS="${LSLAM_TIME_A2_PARAMS:-$ROOT/config/quad_params_no_velocity_tfa300l.yaml}"
WORLD="${LSLAM_TIME_A2_WORLD:-earth_aerial_a3d0_380_extended.wbt}"
DIAG_ON="${LSLAM_TIME_DIAG:-1}"
CONTENTION="${LSLAM_TIME_A2_CONTENTION:-none}"

TIME_JSON="$OUT/time_diag_summary.json"
PROC_CSV="$OUT/proc_samples.csv"
mkdir -p "$(dirname "$TIME_JSON")"
rm -f /tmp/lslam_time_diag_summary.json

if [[ "$DIAG_ON" == "1" ]]; then
  export LSLAM_TIME_DIAG=1
  export LSLAM_TIME_DIAG_SUMMARY_PATH="$TIME_JSON"
else
  unset LSLAM_TIME_DIAG || true
  unset LSLAM_TIME_DIAG_SUMMARY_PATH || true
fi

if [[ "${LSLAM_TIME_A2_VISUAL_PROFILE:-0}" == "1" ]]; then
  export LSLAM_VISUAL_PROFILE=1
  export LSLAM_VISUAL_PROFILE_PATH="$OUT/lslam_visual_profile.csv"
fi
unset LSLAM_DYNAMIC_DIAG || true

WALL_START=$(date +%s)

{
  echo "run_id=${RUN_ID}"
  echo "series=LSLAM-TIME-A2"
  echo "params=${PARAMS}"
  echo "plan=${PLAN}"
  echo "world=${WORLD}"
  echo "globalslam=false"
  echo "viewer=none"
  echo "LSLAM_TIME_DIAG=${DIAG_ON}"
  echo "LSLAM_TIME_DIAG_SUMMARY_PATH=${TIME_JSON:-unset}"
  echo "LSLAM_TIME_A2_CONTENTION=${CONTENTION}"
  echo "LSLAM_VISUAL_PROFILE=${LSLAM_VISUAL_PROFILE:-0}"
  echo "traj_v_max_xy=5.0"
  echo "tracker_v_max_xy=5.5"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "git_head=$(cd "$ROOT" && git rev-parse HEAD 2>/dev/null || echo unknown)"
  echo "git_dirty_count=$(cd "$ROOT" && git status --porcelain 2>/dev/null | wc -l)"
} | tee "$OUT/run_meta.txt"

(
  cd "$ROOT"
  ./launch/stacks/webots_quad_laser.sh --world "$WORLD" \
    --params-file "$PARAMS" \
    --viewer none \
    --no-keyboard \
    --traj-v-max-xy 5.0 \
    --tracker-v-max-xy 5.5 \
    --globalslam false \
    --auto-start-plan false \
    --control-plan "$PLAN" \
    > "$OUT/launch_mission.log" 2>&1
) &
LAUNCH_PID=$!
echo "launch_pid=${LAUNCH_PID}" | tee -a "$OUT/run_meta.txt"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$ROOT/install/setup.bash"
set -u

python3 "$ROOT/tools/analysis/lslam_time_a2_sample_proc.py" \
  --out "$PROC_CSV" --stop-file /tmp/lslam_time_a2_recorder_stop --interval 2.0 \
  > "$OUT/proc_sampler.log" 2>&1 &
PROC_PID=$!
echo "proc_sampler_pid=${PROC_PID}" >> "$OUT/run_meta.txt"

echo "waiting for /odometry ..."
TOPICS_OK=0
for i in $(seq 1 300); do
  if ros2 topic list 2>/dev/null | grep -qx /odometry; then
    echo "topics up after ${i}s"
    TOPICS_OK=1
    break
  fi
  sleep 1
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "error: launch exited early" >&2
    tail -100 "$OUT/launch_mission.log" >&2 || true
    exit 1
  fi
done
if [[ "$TOPICS_OK" -ne 1 ]]; then
  echo "error: /odometry never appeared" >&2
  exit 1
fi

# launch/stacks/webots_quad_integrated.sh --auto-start-plan uses cmd 104 ('h') only; we start via 114 ('r') once
# webot_service is up (TakeOff needs it synchronously).
echo "waiting for /webot_service ..."
for _j in $(seq 1 180); do
  if ros2 service list 2>/dev/null | grep -q '^/webot_service$'; then
    sleep 3
    echo "requesting control plan start (SimpleServ cmd 114 / 'r') ..."
    if ros2 service call /control_run_service interfaces/srv/SimpleServ "{cmd: 114}" \
        >> "$OUT/plan_start.log" 2>&1; then
      echo "plan_start_ok" >> "$OUT/run_meta.txt"
    else
      echo "warn: plan start service call failed" | tee -a "$OUT/plan_start.log"
    fi
    break
  fi
  sleep 1
done

# Bounded computational contention (documented)
STRESS_PID=""
if [[ "$CONTENTION" == "taskset" ]]; then
  for _ in $(seq 1 60); do
  LS_PID=$(pgrep -f 'component_container.*quad_experiment' | head -1 || true)
    if [[ -n "$LS_PID" ]]; then
      taskset -cp 0 "$LS_PID" >> "$OUT/contention.log" 2>&1 || true
      echo "taskset applied to localslam pid=$LS_PID" | tee -a "$OUT/contention.log"
      break
    fi
    sleep 1
  done
elif [[ "$CONTENTION" == "stress" ]]; then
  if command -v stress-ng >/dev/null 2>&1; then
    stress-ng --cpu 2 --cpu-load 65 --timeout 7200 > "$OUT/contention_stress.log" 2>&1 &
    STRESS_PID=$!
    echo "stress-ng pid=${STRESS_PID}" | tee -a "$OUT/contention.log"
  else
    echo "warn: stress-ng missing; falling back to taskset-only" | tee -a "$OUT/contention.log"
    LS_PID=$(pgrep -f 'component_container.*quad_experiment' | head -1 || true)
    [[ -n "$LS_PID" ]] && taskset -cp 0 "$LS_PID" >> "$OUT/contention.log" 2>&1 || true
  fi
fi

python3 "$ROOT/tools/analysis/a3c_record_trajectories.py" \
  --out-dir "$OUT" --max-sec 7200 --stop-file /tmp/lslam_time_a2_recorder_stop \
  > "$OUT/recorder.log" 2>&1 &
REC_PID=$!
echo "recorder_pid=${REC_PID}" >> "$OUT/run_meta.txt"

echo "waiting for plan completion ..."
DONE=0
for i in $(seq 1 3600); do
  if rg -q "no more commands to execute" "$OUT/launch_mission.log" 2>/dev/null; then
    DONE=1
    echo "mission complete at poll ${i}"
    break
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "launch ended before completion marker"
    break
  fi
  if (( i % 60 == 0 )); then
    if [[ -f "$TIME_JSON" ]]; then
      echo "poll=${i}s time_diag_bytes=$(wc -c < "$TIME_JSON")"
    else
      echo "poll=${i}s time_diag=pending"
    fi
  fi
  sleep 1
done

sleep 5
touch /tmp/lslam_time_a2_recorder_stop
wait "$REC_PID" 2>/dev/null || true
wait "$PROC_PID" 2>/dev/null || true
[[ -n "$STRESS_PID" ]] && kill -TERM "$STRESS_PID" 2>/dev/null || true

# Graceful shutdown for time_diag flush (localslam_component destructor)
pkill -TERM -P "$LAUNCH_PID" 2>/dev/null || true
kill -TERM "$LAUNCH_PID" 2>/dev/null || true
sleep 3
pkill -TERM -f 'webots-bin|component_container.*quad_experiment|robot_launch.py|quad_experiment.launch' 2>/dev/null || true
sleep 3
pkill -KILL -f 'webots-bin|component_container.*quad_experiment' 2>/dev/null || true
wait "$LAUNCH_PID" 2>/dev/null || true

WALL_END=$(date +%s)
WALL_SEC=$((WALL_END - WALL_START))

if [[ ! -f "$TIME_JSON" && -f /tmp/lslam_time_diag_summary.json && "$DIAG_ON" == "1" ]]; then
  cp -a /tmp/lslam_time_diag_summary.json "$TIME_JSON"
  echo "warn: diag summary copied from /tmp fallback" >> "$OUT/run_meta.txt"
fi
if [[ -f "$TIME_JSON" ]]; then
  python3 "$ROOT/tools/analysis/time_diag_summarize.py" "$TIME_JSON" \
    > "$OUT/time_diag_summary.txt" 2>&1 || true
fi

set +u
python3 "$ROOT/tools/analysis/a3c_analyze_ate.py" --run-dir "$OUT" \
  > "$OUT/ate_summary.json.print" 2>&1 || true
set -u

{
  echo "finished_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "mission_done_marker=${DONE}"
  echo "wall_clock_sec=${WALL_SEC}"
  echo "time_diag_exists=$([[ -f "$TIME_JSON" ]] && echo yes || echo no)"
  echo "time_diag_bytes=$(wc -c < "$TIME_JSON" 2>/dev/null || echo 0)"
  rg -n "no more commands|Prediction_model|Mono_cam_frame_period|Data_origin" \
    "$OUT/launch_mission.log" 2>/dev/null | head -40 || true
} | tee -a "$OUT/run_meta.txt"

echo "TIME-A2 ${RUN_ID} finished done=${DONE} wall_s=${WALL_SEC} out=${OUT}"