#!/usr/bin/env bash
# Sample per-thread CPU for component_container until stop-file exists.
set -euo pipefail
OUT="${1:?csv path}"
STOP="${2:-/tmp/lslam_compute_a2_recorder_stop}"
INTERVAL="${3:-2}"
mkdir -p "$(dirname "$OUT")"
: > "$OUT"
echo "wall_t,pid,tid,pcpu,comm" > "$OUT"
t0=$(date +%s.%N)
while [[ ! -f "$STOP" ]]; do
  pid=$(pgrep -f 'component_container.*quad_experiment' | head -1 || true)
  if [[ -n "$pid" ]]; then
    now=$(date +%s.%N)
    wt=$(python3 -c "print(f'{$now - $t0:.3f}')")
    pidstat -t -p "$pid" "$INTERVAL" 1 2>/dev/null | awk -v wt="$wt" -v pid="$pid" '
      /^[[:space:]]*[0-9]/ && NF>= 8 {
        tid=$2; pcpu=$8; comm=$NF;
        gsub(/,/,"",comm);
        print wt "," pid "," tid "," pcpu "," comm
      }' >> "$OUT" || true
  else
    sleep "$INTERVAL"
  fi
done