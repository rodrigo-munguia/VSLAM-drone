#!/usr/bin/env bash
# VSLAM-XENV-A3b — Mode 1 + plot2 B1 mission + profile/ATE evidence.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
EVID="$ROOT/docs/evidence/vslam_xenv_a3b"
OUT="$EVID/raw/b1_mode1_plot2"
mkdir -p "$OUT" "$EVID/screenshots"
: > "$OUT/launch_mission.log"
rm -f /tmp/vslam_xenv_a3b_recorder_stop

PLAN="$ROOT/config/missions/legacy/control_plan_zaca_b1_rectangle_70m.txt"
BASE="$ROOT/config/quad_params_no_velocity_tfa300l.yaml"
OVERLAY="$ROOT/config/zaca_b1_mode1_overlay.yaml"
PARAMS="$OUT/merged_params.yaml"
python3 "$ROOT/tools/analysis/merge_ros_params_yaml.py" "$BASE" "$OVERLAY" -o "$PARAMS"
if ! grep -q 'Initialization_mode: historical_attitude' "$PARAMS"; then
  echo "error: merged params missing historical_attitude" >&2
  exit 1
fi
if ! grep -q '^/lslam:' "$PARAMS"; then
  echo "error: merged params missing /lslam section" >&2
  exit 1
fi

export DISPLAY="${DISPLAY:-:1}"
export WEBOTS_HOME="${WEBOTS_HOME:-/usr/local/webots}"

{
  echo "series=VSLAM-XENV-A3b"
  echo "plan=$PLAN"
  echo "params=$PARAMS"
  echo "viewer=plot2"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
} | tee "$OUT/run_meta.txt"

(
  cd "$ROOT"
  ./launch/stacks/webots_quad_laser.sh --world zaca/zaca_aerial.wbt \
    --params-file "$PARAMS" \
    --viewer plot2 \
    --no-keyboard \
    --traj-v-max-xy 5.0 \
    --tracker-v-max-xy 5.5 \
    --globalslam false \
    --auto-start-plan true \
    --control-plan "$PLAN" \
    >> "$OUT/launch_mission.log" 2>&1
) &
LPID=$!
echo "launch_pid=$LPID" >> "$OUT/run_meta.txt"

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
    sleep 10
    break
  fi
  sleep 1
  if ! kill -0 "$LPID" 2>/dev/null; then
    echo "error: launch died early" >&2
    tail -60 "$OUT/launch_mission.log" >&2
    exit 1
  fi
done

python3 "$ROOT/tools/analysis/a3c_record_trajectories.py" \
  --out-dir "$OUT" --max-sec 7200 --stop-file /tmp/vslam_xenv_a3b_recorder_stop \
  > "$OUT/recorder.log" 2>&1 &
REC_PID=$!

DONE=0
for i in $(seq 1 5400); do
  if grep -q "no more commands to execute" "$OUT/launch_mission.log" 2>/dev/null; then
    DONE=1
    echo "mission complete poll=${i}" | tee -a "$OUT/run_meta.txt"
    break
  fi
  if ! kill -0 "$LPID" 2>/dev/null; then
    break
  fi
  sleep 1
done

sleep 5
touch /tmp/vslam_xenv_a3b_recorder_stop
wait "$REC_PID" 2>/dev/null || true

pkill -TERM -P "$LPID" 2>/dev/null || true
kill -TERM "$LPID" 2>/dev/null || true
sleep 3
pkill -TERM -f 'webots-bin|component_container.*quad_experiment|robot_launch.py|quad_experiment.launch|plot2' 2>/dev/null || true
sleep 3
pkill -KILL -f 'webots-bin|component_container.*quad_experiment' 2>/dev/null || true
wait "$LPID" 2>/dev/null || true

grep -E 'Initialization_mode=|Mode1 C1|initialization_epoch mode=' \
  "$OUT/launch_mission.log" >> "$OUT/init_trace.log" 2>/dev/null || true

python3 "$ROOT/tools/analysis/a3c_analyze_ate.py" --run-dir "$OUT" \
  > "$OUT/ate_summary.json.print" 2>&1 || true
python3 "$ROOT/tools/analysis/vslam_xenv_a3_plot.py" --run-dir "$OUT" \
  -o "$EVID/trajectory_gt_vs_local.png" 2>&1 || true
python3 "$ROOT/tools/analysis/vslam_xenv_a3b_profile.py" --run-dir "$OUT" \
  --launch-log "$OUT/launch_mission.log" -o "$EVID/analysis" 2>&1 || true

{
  echo "finished_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "mission_done_marker=${DONE}"
} | tee -a "$OUT/run_meta.txt"

echo "A3b finished done=${DONE} evidence=$EVID"