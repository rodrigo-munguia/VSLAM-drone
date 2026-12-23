#!/usr/bin/env bash
# LSLAM-TIME-D3: final production Webots–Plot2 validation (LocalSLAM + GlobalSLAM, no timing overlays).
# Usage: lslam_time_d3_run.sh [run_id]
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUN_ID="${1:-d3-r1-production}"
EVID_ROOT="${LSLAM_TIME_D3_EVID:-$ROOT/docs/evidence/lslam_time_d3}"
OUT="$EVID_ROOT/raw/${RUN_ID}"
mkdir -p "$OUT" "$OUT/ba_d5"
: > "$OUT/launch_mission.log"
rm -f /tmp/lslam_time_d3_recorder_stop

PLAN="${LSLAM_TIME_D3_PLAN:-$ROOT/config/missions/legacy/control_plan_lslam_dyn_a3_rect100.txt}"
WORLD="${LSLAM_TIME_D3_WORLD:-earth_aerial_a3d0_380_extended.wbt}"
PARAMS_SRC="${LSLAM_TIME_D3_PARAMS:-$ROOT/config/quad_params_no_velocity_tfa300l.yaml}"
PARAMS="$OUT/params_effective.yaml"
VIEWER="${LSLAM_TIME_D3_VIEWER:-plot2}"
PLOT_LABEL="D3_PROD"

cp -a "$PARAMS_SRC" "$PARAMS"

python3 - <<'PY' "$PARAMS" "$PLOT_LABEL" "$OUT/plot2_label.patch.yaml"
import sys, yaml
p, label, patch = sys.argv[1:4]
with open(p) as f:
    d = yaml.safe_load(f)
d.setdefault("/plot2", {"ros__parameters": {}})
d["/plot2"]["ros__parameters"]["label_logs"] = label
with open(patch, "w") as f:
    yaml.dump({"/plot2": d["/plot2"]}, f, default_flow_style=False)
PY
python3 - <<'PY' "$PARAMS" "$OUT/plot2_label.patch.yaml" "$PARAMS"
import sys, yaml
base, patch, out = sys.argv[1:4]
with open(base) as f:
    b = yaml.safe_load(f)
with open(patch) as f:
    p = yaml.safe_load(f)
for k, v in p.items():
    if k not in b:
        b[k] = v
    else:
        b[k]["ros__parameters"].update(v["ros__parameters"])
with open(out, "w") as f:
    yaml.dump(b, f, default_flow_style=False, sort_keys=False)
PY

TIME_JSON="$OUT/time_diag_summary.json"
rm -f /tmp/lslam_time_diag_summary.json
export LSLAM_TIME_DIAG=1
export LSLAM_TIME_DIAG_SUMMARY_PATH="$TIME_JSON"
export GSLAM_KF_Z_ADMIT_DIAG=1
export GSLAM_BA_D5_DIR="$OUT/ba_d5"
unset GSLAM_INIT_HYBRID_KF_Z_ABS || true

WALL_START=$(date +%s)
{
  echo "series=LSLAM-TIME-D3"
  echo "run_id=${RUN_ID}"
  echo "predecessor=TIME-D2a"
  echo "plan=${PLAN}"
  echo "world=${WORLD}"
  echo "params=${PARAMS}"
  echo "params_source=${PARAMS_SRC}"
  echo "viewer=${VIEWER}"
  echo "timing_overlay=none (production yaml only)"
  echo "globalslam=true"
  echo "enable_visual_loop_closure=true"
  echo "apply_visual_loop_corrections=false"
  echo "apply_ba_corrections=false"
  echo "Slam_feedback=from_yaml (expected false)"
  echo "traj_v_max_xy=5.0"
  echo "tracker_v_max_xy=5.5"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "git_head=$(cd "$ROOT" && git rev-parse HEAD 2>/dev/null || echo unknown)"
} | tee "$OUT/run_meta.txt"

mkdir -p "$ROOT/logs"
(
  cd "$ROOT"
  ./launch/stacks/webots_quad_laser.sh --world "$WORLD" \
    --params-file "$PARAMS" \
    --viewer "$VIEWER" \
    --no-keyboard \
    --traj-v-max-xy 5.0 \
    --tracker-v-max-xy 5.5 \
    --globalslam true \
    --enable-tag-loop-closure false \
    --enable-visual-loop-closure true \
    --apply-ba-corrections false \
    --apply-tag-loop-corrections false \
    --apply-visual-loop-corrections false \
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

for i in $(seq 1 300); do
  if ros2 topic list 2>/dev/null | grep -qx /odometry; then break; fi
  sleep 1
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "error: launch exited early" >&2
    tail -80 "$OUT/launch_mission.log" >&2 || true
    exit 1
  fi
done

for _j in $(seq 1 180); do
  if ros2 service list 2>/dev/null | grep -q '^/webot_service$'; then
    sleep 3
    ros2 service call /control_run_service interfaces/srv/SimpleServ "{cmd: 114}" \
      >> "$OUT/plan_start.log" 2>&1 || true
    break
  fi
  sleep 1
done

python3 "$ROOT/tools/analysis/a3c_record_trajectories.py" \
  --out-dir "$OUT" --max-sec 7200 --stop-file /tmp/lslam_time_d3_recorder_stop \
  > "$OUT/recorder.log" 2>&1 &
REC_PID=$!
echo "recorder_pid=${REC_PID}" >> "$OUT/run_meta.txt"

DONE=0
for i in $(seq 1 5400); do
  if rg -q "no more commands to execute" "$OUT/launch_mission.log" 2>/dev/null; then
    DONE=1
    echo "mission complete at poll ${i}"
    break
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then break; fi
  sleep 1
done

sleep 5
touch /tmp/lslam_time_d3_recorder_stop
wait "$REC_PID" 2>/dev/null || true

pkill -TERM -f 'webots-bin|component_container.*quad_experiment|robot_launch.py|quad_experiment.launch' 2>/dev/null || true
sleep 3
pkill -KILL -f 'webots-bin|component_container.*quad_experiment' 2>/dev/null || true
wait "$LAUNCH_PID" 2>/dev/null || true

WALL_END=$(date +%s)
WALL_SEC=$((WALL_END - WALL_START))

if [[ -f /tmp/lslam_time_diag_summary.json && ! -f "$TIME_JSON" ]]; then
  cp -a /tmp/lslam_time_diag_summary.json "$TIME_JSON"
fi

python3 "$ROOT/tools/analysis/a3c_analyze_ate.py" --run-dir "$OUT" \
  > "$OUT/ate_summary.txt" 2>&1 || true

LATEST_LOG=$(ls -t "$ROOT/logs/"${PLOT_LABEL}_*.csv 2>/dev/null | head -1 || true)
if [[ -n "$LATEST_LOG" ]]; then
  cp -a "$LATEST_LOG" "$OUT/plot2_logger.csv"
  echo "plot2_logger_csv=$OUT/plot2_logger.csv" >> "$OUT/run_meta.txt"
fi

{
  echo "finished_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "mission_done_marker=${DONE}"
  echo "wall_clock_sec=${WALL_SEC}"
  rg -n "visual LC|GlobalLoopCommitted|keyframe|ERROR|FATAL|Local SLAM feedback" \
    "$OUT/launch_mission.log" | head -100 || true
} | tee -a "$OUT/run_meta.txt"

echo "D3 ${RUN_ID} done=${DONE} wall_s=${WALL_SEC} out=${OUT}"