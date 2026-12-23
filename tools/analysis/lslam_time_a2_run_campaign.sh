#!/usr/bin/env bash
# Run full LSLAM-TIME-A2 matrix (sequential). Logs to docs/evidence/lslam_time_a2/campaign.log
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUNNER="$ROOT/tools/analysis/lslam_time_a2_run_mission.sh"
EVID="$ROOT/docs/evidence/lslam_time_a2"
mkdir -p "$EVID/raw"
LOG="$EVID/campaign.log"
exec > >(tee -a "$LOG") 2>&1

echo "=== LSLAM-TIME-A2 campaign $(date -u +%Y-%m-%dT%H:%M:%SZ) ==="

run() {
  local id="$1" plan="$2"
  export LSLAM_TIME_A2_CONTENTION="${3:-none}"
  export LSLAM_TIME_A2_VISUAL_PROFILE="${4:-0}"
  export LSLAM_TIME_DIAG="${5:-1}"
  echo "--- starting $id plan=$plan contention=$LSLAM_TIME_A2_CONTENTION diag=$LSLAM_TIME_DIAG ---"
  "$RUNNER" "$id" "$plan"
}

# A2-01 hover (skip if raw/a2-01-hover/time_diag_summary.json already exists)
if [[ ! -f "$EVID/raw/a2-01-hover/time_diag_summary.json" ]]; then
  run a2-01-hover config/missions/legacy/control_plan_lslam_time_a2_hover.txt none 0 1
else
  echo "skip a2-01-hover (existing artifact)"
fi

# A2-02 straight
run a2-02-straight config/missions/legacy/control_plan_a3d0_speed_smoke.txt none 0 1

# A2-03 rectangle
export LSLAM_TIME_A2_VISUAL_PROFILE=1
run a2-03-rect-r1 config/missions/legacy/control_plan_lslam_dyn_a3_rect100.txt none 1 1

# A2-04 repeats (2 more → 3 total rectangle with r1)
run a2-04-rect-r2 config/missions/legacy/control_plan_lslam_dyn_a3_rect100.txt none 1 1
run a2-04-rect-r3 config/missions/legacy/control_plan_lslam_dyn_a3_rect100.txt none 1 1

# A2-05 contention
run a2-05-rect-stress config/missions/legacy/control_plan_lslam_dyn_a3_rect100.txt stress 1 1

# A2-07 diagnostic overhead (skip A2-06 — deferred)
run a2-07-rect-nodiag config/missions/legacy/control_plan_lslam_dyn_a3_rect100.txt none 1 0

echo "=== campaign complete $(date -u +%Y-%m-%dT%H:%M:%SZ) ==="
python3 "$ROOT/tools/analysis/lslam_time_a2_aggregate.py" \
  --raw-root "$EVID/raw" \
  --map "$EVID/run_experiment_map.csv" \
  --out "$EVID/BASELINE_METRICS.csv" || true