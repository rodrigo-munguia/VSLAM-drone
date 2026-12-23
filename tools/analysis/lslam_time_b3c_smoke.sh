#!/usr/bin/env bash
# LSLAM-TIME-B3c: Webots smoke after epoch-init temporal fix.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
EVID="$ROOT/docs/evidence/lslam_time_b3c/raw"
mkdir -p "$EVID"
OUT="$EVID/b3c-smoke-01"
mkdir -p "$OUT"
TIME_JSON="$OUT/time_diag_summary.json"
rm -f /tmp/lslam_time_diag_summary.json
export LSLAM_TIME_DIAG=1
export LSLAM_TIME_DIAG_SUMMARY_PATH="$TIME_JSON"

PARAMS="$ROOT/config/quad_params_no_velocity_tfa300l.yaml"
OVERLAY="$ROOT/config/lslam_time_b3b_meas_overlay.yaml"
MERGED="$OUT/params_merged.yaml"
PLAN="${LSLAM_TIME_B3C_PLAN:-$ROOT/config/missions/legacy/control_plan_lslam_time_a2_hover.txt}"
WORLD="${LSLAM_TIME_B3C_WORLD:-earth_aerial_a3d0_380_extended.wbt}"
WALL_TIMEOUT_S="${LSLAM_TIME_B3C_WALL_TIMEOUT_S:-150}"

python3 - <<'PY' "$PARAMS" "$OVERLAY" "$MERGED"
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

{
  echo "series=LSLAM-TIME-B3c"
  echo "params=${PARAMS}"
  echo "overlay=${OVERLAY}"
  echo "merged=${MERGED}"
  echo "plan=${PLAN}"
  echo "wall_timeout_s=${WALL_TIMEOUT_S}"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
} | tee "$OUT/run_meta.txt"

set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$ROOT/install/setup.bash" 2>/dev/null || true
set -u

(
  cd "$ROOT"
  timeout "${WALL_TIMEOUT_S}" ./launch/stacks/webots_quad_laser.sh --world "$WORLD" \
    --params-file "$MERGED" \
    --viewer none \
    --no-keyboard \
    --traj-v-max-xy 5.0 \
    --tracker-v-max-xy 5.5 \
    --globalslam false \
    --control-plan "$PLAN" \
    --auto-start-plan true
) >"$OUT/launch.log" 2>&1 || true

pkill -TERM -f 'webots-bin|component_container.*quad_experiment|robot_launch.py|quad_experiment.launch' 2>/dev/null || true
sleep 2
pkill -KILL -f 'webots-bin|component_container.*quad_experiment' 2>/dev/null || true

if [[ -f "$TIME_JSON" ]]; then
  echo "time_diag_summary: $TIME_JSON"
fi
echo "Smoke artifacts: $OUT"