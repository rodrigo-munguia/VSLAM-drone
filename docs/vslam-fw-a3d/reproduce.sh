#!/usr/bin/env bash
set -euo pipefail
export PYTHONPATH="src/webot_package:${PYTHONPATH:-}" PYTHONDONTWRITEBYTECODE=1
o=${2:-/tmp/fw-a3d}
d=docs/vslam-fw-a3d
mkdir -p "$o"
run() {
  local tag=$1 profile=$2
  shift 2
  python3 -m webot_package.mission_runner --mission "$d/north-long.mission.json" \
    --environment earth_aerial_a3d0_380_extended.wbt --profile "$profile" \
    --mode fast --no-rendering --log "$o/$tag.jsonl" "$@"
}
case ${1:-} in
  preflight|flights)
    options=()
    if [[ $1 == preflight ]]; then options+=(--dry-run); fi
    for case_id in e1 e2 e3; do
      case "$case_id" in
        e1) p=docs/contracts/examples/fw-forward.profile.json ;;
        e2) p=docs/vslam-mission-a7/fw-10.profile.json ;;
        e3) p=docs/vslam-mission-a3b/fw-25.profile.json ;;
      esac
      code=0
      run "$case_id" "$p" --disturbance fw-disturbance-moderate "${options[@]}" >"$o/$case_id.$1.console" 2>&1 || code=$?
      printf '%s %s\n' "$case_id" "$code"
      if [[ "$1" == flights && "$case_id" == e2 && "$code" -ne 0 ]] && {
        rg -q 'disturbance_air_envelope' "$o/e2.flights.console" ||
          { [[ -f "$o/e2.jsonl" ]] && rg -q 'disturbance_air_envelope' "$o/e2.jsonl"; }
      }; then
        code=0
        run e2-light "$p" --disturbance fw-disturbance-light >"$o/e2-light.console" 2>&1 || code=$?
        printf '%s %s\n' e2-light "$code"
      fi
    done
    ;;
  analysis)
    for n in e1 e3; do
      python3 -m webot_package.mission_results --log "$o/$n.jsonl" \
        --manifest "$o/$n.jsonl.manifest.json" --summary "$o/$n.common.json" \
        --states "$o/$n.states" --intervals "$o/$n.intervals"
    done
    target=${3:-"$o/evidence"}
    python3 tools/analysis/validate_fw_a3d_motion.py "$o" "$target"
    python3 tools/analysis/diagnose_fw_a3d_envelope.py > "$target/envelope-diagnostics.json"
    ;;
  *) echo "Usage: bash $0 {preflight|flights|analysis} [output-directory] [evidence-directory]" >&2; exit 2 ;;
esac
