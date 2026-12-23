#!/usr/bin/env bash
# LSLAM-TIME-C3: one GlobalSLAM integration flight (measurement-time LocalSLAM).
# Usage: lslam_time_c3_run.sh [run_id]
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUN_ID="${1:-c3-r1-measurement}"
EVID_ROOT="${LSLAM_TIME_C3_EVID:-$ROOT/docs/evidence/lslam_time_c3}"
OUT="$EVID_ROOT/raw/${RUN_ID}"
mkdir -p "$OUT" "$OUT/ba_d5"
: > "$OUT/launch_mission.log"
rm -f /tmp/lslam_time_c3_recorder_stop

PLAN="$ROOT/config/missions/legacy/control_plan_a3f_rect380_revisit40.txt"
WORLD="earth_aerial_a3d0_380.wbt"
BASE_PARAMS="$ROOT/config/quad_params_a3d0_tfa300l.yaml"
OVERLAY="$ROOT/config/lslam_time_c3_r1_overlay.yaml"
PARAMS="$OUT/params_effective.yaml"
VIEWER=plot2
PLOT_LABEL="C3_R1"

python3 - <<'PY' "$BASE_PARAMS" "$OVERLAY" "$PARAMS"
import sys, yaml
base, over, out = sys.argv[1:4]
with open(base) as f:
    b = yaml.safe_load(f)
with open(over) as f:
    o = yaml.safe_load(f)
for key, sect in o.items():
    if key not in b:
        b[key] = sect
    else:
        b[key]["ros__parameters"].update(sect["ros__parameters"])
with open(out, "w") as f:
    yaml.dump(b, f, default_flow_style=False, sort_keys=False)
PY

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
unset GSLAM_INIT_HYBRID_KF_Z_ABS || true
export GSLAM_KF_Z_ADMIT_DIAG=1
export GSLAM_BA_D5_DIR="$OUT/ba_d5"

WALL_START=$(date +%s)
{
  echo "series=LSLAM-TIME-C3"
  echo "run_id=${RUN_ID}"
  echo "reference_experiment=gslam_visual_loop_a3f/run_T_hybrid_revisit40"
  echo "plan=${PLAN}"
  echo "world=${WORLD}"
  echo "params=${PARAMS}"
  echo "viewer=${VIEWER}"
  echo "enable_visual_loop_closure=true"
  echo "apply_visual_loop_corrections=false (same as A3f reference)"
  echo "globalslam=true"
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
    --auto-start-plan true \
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

python3 "$ROOT/tools/analysis/a3c_record_trajectories.py" \
  --out-dir "$OUT" --max-sec 3600 --stop-file /tmp/lslam_time_c3_recorder_stop \
  > "$OUT/recorder.log" 2>&1 &
REC_PID=$!
echo "recorder_pid=${REC_PID}" >> "$OUT/run_meta.txt"

DONE=0
for i in $(seq 1 2400); do
  if rg -q "no more commands to execute" "$OUT/launch_mission.log" 2>/dev/null; then
    DONE=1
    echo "mission complete at poll ${i}"
    break
  fi
  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then break; fi
  sleep 1
done

sleep 5
touch /tmp/lslam_time_c3_recorder_stop
wait "$REC_PID" 2>/dev/null || true

pkill -TERM -P "$LAUNCH_PID" 2>/dev/null || true
kill -TERM "$LAUNCH_PID" 2>/dev/null || true
sleep 2
pkill -TERM -f 'webots-bin|component_container.*quad_experiment|robot_launch.py|quad_experiment.launch' 2>/dev/null || true
sleep 2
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
  rg -n "hybrid_z_abs=|visual LC significance|GlobalLoopCommitted|visual LC: matched|Local SLAM feedback" \
    "$OUT/launch_mission.log" | head -80 || true
} | tee -a "$OUT/run_meta.txt"

echo "C3 ${RUN_ID} done=${DONE} wall_s=${WALL_SEC} out=${OUT}"