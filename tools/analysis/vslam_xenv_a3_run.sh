#!/usr/bin/env bash
# VSLAM-XENV-A3 — single Zaca B1 mission + trajectory recorder + ATE summary.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
EVID="$ROOT/docs/evidence/vslam_xenv_a3"
OUT="$EVID/raw/b1_mission"
mkdir -p "$OUT"
: > "$OUT/launch_mission.log"
rm -f /tmp/vslam_xenv_a3_recorder_stop

PLAN="$ROOT/config/missions/legacy/control_plan_zaca_b1_rectangle_70m.txt"
WORLD="zaca/zaca_aerial.wbt"
BASE_PARAMS="$ROOT/config/quad_params_no_velocity_tfa300l.yaml"
OVERLAY="$ROOT/config/zaca_b1_mode1_overlay.yaml"
PARAMS="$OUT/merged_params_zaca_b1.yaml"
python3 "$ROOT/tools/analysis/merge_ros_params_yaml.py" "$BASE_PARAMS" "$OVERLAY" -o "$PARAMS"

WALL_START=$(date +%s)
{
  echo "series=VSLAM-XENV-A3"
  echo "plan=${PLAN}"
  echo "world=${WORLD}"
  echo "params=${PARAMS}"
  echo "base_params=${BASE_PARAMS}"
  echo "overlay=${OVERLAY}"
  echo "globalslam=false"
  echo "viewer=none"
  echo "traj_v_max_xy=5.0"
  echo "tracker_v_max_xy=5.5"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
} | tee "$OUT/run_meta.txt"

export DISPLAY="${DISPLAY:-:1}"
export WEBOTS_HOME="${WEBOTS_HOME:-/usr/local/webots}"

(
  cd "$ROOT"
  ./launch/stacks/webots_quad_laser.sh --world "$WORLD" \
    --params-file "$PARAMS" \
    --viewer none \
    --no-keyboard \
    --traj-v-max-xy 5.0 \
    --tracker-v-max-xy 5.5 \
    --globalslam false \
    --auto-start-plan true \
    --control-plan "$PLAN" \
    >> "$OUT/launch_mission.log" 2>&1
) &
LAUNCH_PID=$!
echo "launch_pid=${LAUNCH_PID}" >> "$OUT/run_meta.txt"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$ROOT/install/setup.bash"
set -u

for i in $(seq 1 360); do
  if ros2 topic list 2>/dev/null | grep -qx /odometry \
    && ros2 service list 2>/dev/null | grep -q '^/webot_service$'; then
    echo "bringup ready after ${i}s" | tee -a "$OUT/run_meta.txt"
    sleep 8
    break
  fi
  sleep 1
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "error: launch exited early at ${i}s" | tee -a "$OUT/run_meta.txt"
    tail -80 "$OUT/launch_mission.log" >&2 || true
    exit 1
  fi
done

python3 "$ROOT/tools/analysis/a3c_record_trajectories.py" \
  --out-dir "$OUT" --max-sec 7200 --stop-file /tmp/vslam_xenv_a3_recorder_stop \
  > "$OUT/recorder.log" 2>&1 &
REC_PID=$!

DONE=0
for i in $(seq 1 5400); do
  if rg -q "no more commands to execute" "$OUT/launch_mission.log" 2>/dev/null; then
    DONE=1
    echo "mission complete poll=${i}" | tee -a "$OUT/run_meta.txt"
    break
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "launch ended before completion at poll=${i}" | tee -a "$OUT/run_meta.txt"
    break
  fi
  if (( i % 120 == 0 )); then
    echo "poll=${i}s ..."
  fi
  sleep 1
done

sleep 5
touch /tmp/vslam_xenv_a3_recorder_stop
wait "$REC_PID" 2>/dev/null || true

pkill -TERM -P "$LAUNCH_PID" 2>/dev/null || true
kill -TERM "$LAUNCH_PID" 2>/dev/null || true
sleep 3
pkill -TERM -f 'webots-bin|component_container.*quad_experiment|robot_launch.py|quad_experiment.launch' 2>/dev/null || true
sleep 3
pkill -KILL -f 'webots-bin|component_container.*quad_experiment' 2>/dev/null || true
wait "$LAUNCH_PID" 2>/dev/null || true

WALL_END=$(date +%s)
python3 "$ROOT/tools/analysis/a3c_analyze_ate.py" --run-dir "$OUT" > "$OUT/ate_summary.json.print" 2>&1 || true

{
  echo "finished_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "mission_done_marker=${DONE}"
  echo "wall_clock_sec=$((WALL_END - WALL_START))"
} | tee -a "$OUT/run_meta.txt"

echo "A3 mission finished done=${DONE} out=${OUT}"