#!/usr/bin/env bash
# LSLAM-TIME-C1b: R1 rectangular mission at Max_freq_output=100 Hz (Plot2 default).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUN_ID="${LSLAM_TIME_C1B_RUN_ID:-c1b-r1-100hz}"
EVID_ROOT="$ROOT/docs/evidence/lslam_time_c1b"
OUT="$EVID_ROOT/raw/${RUN_ID}"
mkdir -p "$OUT"
: > "$OUT/launch_mission.log"
rm -f /tmp/lslam_time_a2_recorder_stop

PLAN="$ROOT/config/missions/legacy/control_plan_lslam_dyn_a3_rect100.txt"
WORLD="${LSLAM_TIME_C1B_WORLD:-earth_aerial_a3d0_380_extended.wbt}"
BASE_PARAMS="$ROOT/config/quad_params_no_velocity_tfa300l.yaml"
OVERLAY="$ROOT/config/lslam_time_c1b_r1_100hz_overlay.yaml"
VIEWER="${LSLAM_TIME_C1B_VIEWER:-plot2}"
PARAMS="$OUT/params_effective.yaml"
PLOT_LABEL="C1B_R1_100HZ"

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
    b.setdefault(k, {"ros__parameters": {}})
    b[k]["ros__parameters"].update(v["ros__parameters"])
with open(out, "w") as f:
    yaml.dump(b, f, default_flow_style=False, sort_keys=False)
PY

TIME_JSON="$OUT/time_diag_summary.json"
rm -f /tmp/lslam_time_diag_summary.json
export LSLAM_TIME_DIAG=1
export LSLAM_TIME_DIAG_SUMMARY_PATH="$TIME_JSON"

WALL_START=$(date +%s)
{
  echo "run_id=${RUN_ID}"
  echo "series=LSLAM-TIME-C1b"
  echo "reference=c1a-r1-measurement_33hz"
  echo "plan=${PLAN}"
  echo "world=${WORLD}"
  echo "params=${PARAMS}"
  echo "viewer=${VIEWER}"
  echo "Max_freq_output=100"
  echo "globalslam=false"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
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
    break
  fi
  sleep 1
done

python3 "$ROOT/tools/analysis/a3c_record_trajectories.py" \
  --out-dir "$OUT" --max-sec 7200 --stop-file /tmp/lslam_time_a2_recorder_stop \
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
touch /tmp/lslam_time_a2_recorder_stop
wait "$REC_PID" 2>/dev/null || true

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

LATEST_LOG=$(ls -t "$ROOT/logs/"${PLOT_LABEL}_*.csv 2>/dev/null | head -1 || true)
if [[ -n "$LATEST_LOG" ]]; then
  cp -a "$LATEST_LOG" "$OUT/plot2_logger.csv"
fi

{
  echo "finished_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "mission_done_marker=${DONE}"
  echo "wall_clock_sec=${WALL_SEC}"
  echo "plot2_logger_csv=$OUT/plot2_logger.csv"
} | tee -a "$OUT/run_meta.txt"

echo "C1b ${RUN_ID} done=${DONE} wall_s=${WALL_SEC} out=${OUT}"