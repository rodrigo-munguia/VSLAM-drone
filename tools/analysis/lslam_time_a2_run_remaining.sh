#!/usr/bin/env bash
# Sequential remaining A2 matrix (single instance via flock).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUNNER="$ROOT/tools/analysis/lslam_time_a2_run_mission.sh"
EVID="$ROOT/docs/evidence/lslam_time_a2"
LOCK="$EVID/.campaign.lock"
exec 9>"$LOCK"
flock -n 9 || { echo "another A2 campaign holds $LOCK"; exit 1; }

LOG="$EVID/campaign_remaining.log"
exec >>"$LOG" 2>&1
echo "=== remaining A2 $(date -u +%Y-%m-%dT%H:%M:%SZ) ==="

run() {
  local id="$1" plan="$2" contention="${3:-none}" vis="${4:-0}" diag="${5:-1}"
  export LSLAM_TIME_A2_CONTENTION="$contention"
  export LSLAM_TIME_A2_VISUAL_PROFILE="$vis"
  export LSLAM_TIME_DIAG="$diag"
  if [[ -f "$EVID/raw/$id/time_diag_summary.json" && "$diag" == "1" ]]; then
    echo "skip $id (diag artifact exists)"
    return 0
  fi
  if [[ "$diag" == "0" && -f "$EVID/raw/$id/run_meta.txt" ]] \
     && rg -q 'mission_done_marker=1' "$EVID/raw/$id/run_meta.txt" 2>/dev/null; then
    echo "skip $id (nodiag run complete)"
    return 0
  fi
  rm -rf "$EVID/raw/$id"
  "$RUNNER" "$id" "$plan"
}

# Minimal required matrix only (see docs/evidence/lslam_time_a2/EXPERIMENT_MATRIX.md).
run a2-01-hover config/missions/legacy/control_plan_lslam_time_a2_hover.txt none 0 1
run a2-02-straight config/missions/legacy/control_plan_a3d0_speed_smoke.txt none 0 1
run a2-03-rect-r1 config/missions/legacy/control_plan_lslam_dyn_a3_rect100.txt none 1 1

python3 "$ROOT/tools/analysis/lslam_time_a2_aggregate.py" \
  --raw-root "$EVID/raw" --map "$EVID/run_experiment_map.csv" --out "$EVID/BASELINE_METRICS.csv"
echo "=== remaining A2 complete $(date -u +%Y-%m-%dT%H:%M:%SZ) ==="