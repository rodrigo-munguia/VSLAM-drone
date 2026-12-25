#!/usr/bin/env bash
# LSLAM-PERF-I4c short operational smoke (20–30 s established mapping).
# Usage: smoke_quad_short.sh <OUT_DIR> [f0|orb1000|default]
# Note: f1 (F1-T) retired after I4-CLOSE; default/unset → shared ORB1000.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
cd "$ROOT"
OUT="${1:?output directory}"
MODE="${2:-f0}"
export OUT
mkdir -p "$OUT" "$OUT/ros-logs"
export EKF_REPO_ROOT="$ROOT"
export LSLAM_BLAS_BACKEND=openblas
unset EKF_LOCALSLAM_BLAS_CONFIGURED EKF_LOCALSLAM_BLAS_MODE
unset LSLAM_BLAS_EFFECTIVE LSLAM_BLAS_FALLBACK LSLAM_OPENBLAS_RESOLVED_LIBDIR
export LD_LIBRARY_PATH=$(echo "${LD_LIBRARY_PATH:-}" | tr ':' '\n' | grep -v openblas | paste -sd:)
# shellcheck source=tools/ensure_localslam_blas.sh
source "$ROOT/tools/ensure_localslam_blas.sh"
ekf_ensure_localslam_blas 2> "$OUT/blas_ensure.txt"
cat "$OUT/blas_ensure.txt"

source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR="$OUT/ros-logs"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((180 + RANDOM % 20))}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LSLAM_VISUAL_PROFILE=1
export LSLAM_VISUAL_PROFILE_PATH="$OUT/visual.csv"
export LSLAM_STAGE_PROFILE=1
export LSLAM_STAGE_PROFILE_PATH="$OUT/stage.csv"
export LSLAM_ATTITUDE_REPRESENTATION=quaternion
export WEBOTS_MODE=fast
export PYTHONPATH="$ROOT/src/webot_package:${PYTHONPATH:-}"
export OPENCV_NUM_THREADS=1
export EKF_VIEWER=none
unset LSLAM_SHARED_ORB
if [[ "$MODE" == "f1" ]]; then
  echo "error: LSLAM_SHARED_ORB=f1 retired after I4-CLOSE; use default/orb1000 or f0" >&2
  exit 1
elif [[ "$MODE" == "orb1000" || "$MODE" == "b3" ]]; then
  MODE=orb1000
  export LSLAM_SHARED_ORB=orb1000
elif [[ "$MODE" == "default" ]]; then
  : # leave LSLAM_SHARED_ORB unset (production default = shared ORB1000)
elif [[ "$MODE" == "f0" ]]; then
  export LSLAM_SHARED_ORB=f0
else
  echo "error: mode must be f0, orb1000, or default, got $MODE" >&2
  exit 1
fi

# Wall budget: allow init + ~25–30 s established mapping, then stop.
SMOKE_WALL_SEC="${SMOKE_WALL_SEC:-55}"

{
  echo "mode=$MODE"
  echo "LSLAM_SHARED_ORB=${LSLAM_SHARED_ORB:-unset}"
  echo "SMOKE_WALL_SEC=$SMOKE_WALL_SEC"
  echo "blas_effective=${LSLAM_BLAS_EFFECTIVE}"
  echo "blas_libdir=${LSLAM_OPENBLAS_RESOLVED_LIBDIR:-}"
  echo "OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-}"
  echo "OPENCV_NUM_THREADS=${OPENCV_NUM_THREADS:-}"
  echo "lib_sha=$(sha256sum install/localslam/lib/liblocalslam_component.so | awk '{print $1}')"
  echo "HEAD=$(git rev-parse HEAD)"
} | tee "$OUT/run_meta.txt"

marker="$OUT/events.ready"
rm -f "$marker" "$OUT/visual.csv" "$OUT/stage.csv"
"$(ros2 pkg prefix rclcpp_components)/lib/rclcpp_components/component_container_mt" \
  >"$OUT/components.log" 2>&1 &
container=$!

python3 docs/evidence/lslam-perf-i1c/scripts/observe_i1c.py "$OUT/events.jsonl" \
  --enable-at 5 --standard-images --attitude-representation quaternion \
  >"$OUT/observer.log" 2>&1 &
observer=$!

cleanup() {
  if kill -0 "$container" 2>/dev/null; then
    grep -aE 'libblas|liblapack|libopenblas|openblas' "/proc/$container/maps" \
      >"$OUT/proc_maps_blas.txt" 2>/dev/null || true
    for cpid in $(pgrep -P "$container" 2>/dev/null); do
      grep -aE 'libblas|liblapack|libopenblas|openblas' "/proc/$cpid/maps" \
        >>"$OUT/proc_maps_blas.txt" 2>/dev/null || true
    done
  fi
  kill -INT "$observer" "$container" "$mission" 2>/dev/null || true
  pkill -TERM -f "webot_package.mission_runner.*${OUT}" 2>/dev/null || true
  pkill -TERM -f 'webots-bin --batch' 2>/dev/null || true
  sleep 2
  kill -TERM "$observer" "$container" "$mission" 2>/dev/null || true
  pkill -KILL -f "webot_package.mission_runner.*${OUT}" 2>/dev/null || true
  pkill -KILL -f 'webots-bin --batch' 2>/dev/null || true
  sleep 1
  kill -KILL "$observer" "$container" "$mission" 2>/dev/null || true
  wait "$observer" "$container" "$mission" 2>/dev/null || true
}
trap cleanup EXIT

for ((i=0; i<180; i++)); do
  [[ -f "$marker" ]] && break
  kill -0 "$observer" || { echo "observer died"; tail -40 "$OUT/observer.log"; exit 1; }
  sleep 0.25
done
[[ -f "$marker" ]] || { echo "observer not ready"; exit 1; }

rg -n 'Numerical backend|OpenBLAS config|localslam_blas|LSLAM_SHARED_ORB' "$OUT/components.log" \
  | tee -a "$OUT/run_meta.txt" || true

sleep 3
# Short mission: kill after wall clock (do not wait for full oval).
bash docs/evidence/lslam-quat-a8/capture_oval.sh "$OUT/dataset" multirotor &
mission=$!
elapsed=0
while kill -0 "$mission" 2>/dev/null; do
  if (( elapsed >= SMOKE_WALL_SEC )); then
    echo "stopping mission at ${SMOKE_WALL_SEC}s wall (short I4c smoke)" | tee -a "$OUT/run_meta.txt"
    kill -INT "$mission" 2>/dev/null || true
    sleep 2
    kill -TERM "$mission" 2>/dev/null || true
    sleep 1
    kill -KILL "$mission" 2>/dev/null || true
    break
  fi
  # Early stop once ~25 s of established mapping (n_feats>=50) seen.
  if [[ -f "$OUT/visual.csv" ]]; then
    steady_s=$(python3 - <<'PY'
import csv
from pathlib import Path
p=Path(__import__("os").environ["OUT"]+"/visual.csv")
rows=list(csv.DictReader(p.open())) if p.exists() else []
steady=[r for r in rows if float(r.get("n_feats") or 0)>=50 and float(r.get("accepted") or 0)>0]
if len(steady)<2:
  print(0); raise SystemExit
# mono_ms is steady_clock ms; convert span
t0=float(steady[0]["mono_ms"]); t1=float(steady[-1]["mono_ms"])
print((t1-t0)/1000.0)
PY
)
    if python3 -c "import sys; sys.exit(0 if float('$steady_s')>=25.0 else 1)"; then
      echo "stopping after ${steady_s}s established mapping" | tee -a "$OUT/run_meta.txt"
      kill -INT "$mission" 2>/dev/null || true
      sleep 2
      kill -TERM "$mission" 2>/dev/null || true
      sleep 1
      kill -KILL "$mission" 2>/dev/null || true
      break
    fi
  fi
  sleep 1
  elapsed=$((elapsed + 1))
done
wait "$mission" 2>/dev/null || true
echo "smoke_done mode=$MODE utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)" | tee -a "$OUT/run_meta.txt"

if [[ -f "$OUT/visual.csv" ]]; then
  OUT="$OUT" python3 - <<'PY' | tee -a "$OUT/run_meta.txt"
import csv, statistics, os
from pathlib import Path
out=Path(os.environ["OUT"])
rows=list(csv.DictReader((out/"visual.csv").open()))
steady=[r for r in rows if float(r.get("n_feats") or 0)>=50 and float(r.get("accepted") or 0)>0]
def med(k):
  v=[float(r[k]) for r in steady if r.get(k) not in (None,"")]
  return statistics.median(v) if v else float("nan")
def p95(k):
  v=sorted(float(r[k]) for r in steady if r.get(k) not in (None,""))
  return v[int(0.95*(len(v)-1))] if v else float("nan")
shared=sum(int(float(r.get("shared_orb_extract") or 0)) for r in steady)
match1=sum(1 for r in steady if int(float(r.get("match_orb_path") or 0))==1)
match2=sum(1 for r in steady if int(float(r.get("match_orb_path") or 0))==2)
print(f"n_rows={len(rows)} n_steady={len(steady)} shared_extract_frames={shared} match_shared={match1} match_orb1000={match2}")
print(f"init_med={med('init_ms'):.3f} match_med={med('match_ms'):.3f} total_med={med('total_ms'):.3f} total_p95={p95('total_ms'):.3f}")
print(f"detect_init_med={med('detect_init_ms'):.3f} detect_match_med={med('detect_match_ms'):.3f}")
print(f"n_feats_med={med('n_feats'):.1f} n_matches_med={med('n_matches'):.1f} ransac_hyps_med={med('ransac_hyps'):.1f}")
if steady:
  t0=float(steady[0]["mono_ms"]); t1=float(steady[-1]["mono_ms"])
  print(f"steady_span_s={(t1-t0)/1000.0:.1f}")
PY
fi
