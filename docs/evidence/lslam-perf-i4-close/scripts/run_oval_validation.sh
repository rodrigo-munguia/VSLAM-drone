#!/usr/bin/env bash
# LSLAM-PERF-I4-CLOSE: one Earth oval per aircraft/front-end (sustained validation).
# Usage: run_oval_validation.sh <OUT_DIR> <f0|orb1000|default> <multirotor|fixed>
# Duration: full earth-rectangle oval (same as I2/I3a) — justified for replenishment + drift.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
cd "$ROOT"
OUT="${1:?output directory}"
MODE="${2:?f0|orb1000|default}"
PLATFORM="${3:?multirotor|fixed}"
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
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((190 + RANDOM % 20))}"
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
case "$MODE" in
  f0) export LSLAM_SHARED_ORB=f0 ;;
  orb1000|b3) MODE=orb1000; export LSLAM_SHARED_ORB=orb1000 ;;
  default) ;; # leave unset — production default after promotion
  *) echo "error: mode must be f0|orb1000|default, got $MODE" >&2; exit 1 ;;
esac

{
  echo "mode=$MODE"
  echo "platform=$PLATFORM"
  echo "LSLAM_SHARED_ORB=${LSLAM_SHARED_ORB:-unset}"
  echo "duration_policy=full_earth_rectangle_oval"
  echo "rationale=sustained mapping, turns, replenishment, horizontal drift (I4-CLOSE)"
  echo "blas_effective=${LSLAM_BLAS_EFFECTIVE}"
  echo "blas_libdir=${LSLAM_OPENBLAS_RESOLVED_LIBDIR:-}"
  echo "OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-}"
  echo "OPENCV_NUM_THREADS=${OPENCV_NUM_THREADS:-}"
  echo "lib_sha=$(sha256sum install/localslam/lib/liblocalslam_component.so | awk '{print $1}')"
  echo "HEAD=$(git rev-parse HEAD)"
  echo "started_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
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
  kill -INT "$observer" "$container" 2>/dev/null || true
  pkill -TERM -f "webot_package.mission_runner.*${OUT}" 2>/dev/null || true
  pkill -TERM -f 'webots-bin --batch' 2>/dev/null || true
  sleep 2
  kill -TERM "$observer" "$container" 2>/dev/null || true
  pkill -KILL -f "webot_package.mission_runner.*${OUT}" 2>/dev/null || true
  pkill -KILL -f 'webots-bin --batch' 2>/dev/null || true
  sleep 1
  kill -KILL "$observer" "$container" 2>/dev/null || true
  wait "$observer" "$container" 2>/dev/null || true
}
trap cleanup EXIT

for ((i=0; i<180; i++)); do
  [[ -f "$marker" ]] && break
  kill -0 "$observer" || { echo "observer died"; tail -40 "$OUT/observer.log"; exit 1; }
  sleep 0.25
done
[[ -f "$marker" ]] || { echo "observer not ready"; exit 1; }

rg -n 'Numerical backend|OpenBLAS config|LSLAM_SHARED_ORB' "$OUT/components.log" \
  | tee -a "$OUT/run_meta.txt" || true

sleep 3
# Full oval — do not early-stop (closure exception for sustained evidence).
bash docs/evidence/lslam-quat-a8/capture_oval.sh "$OUT/dataset" "$PLATFORM" \
  || true
echo "mission_done mode=$MODE platform=$PLATFORM utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)" \
  | tee -a "$OUT/run_meta.txt"
sleep 2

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
print(f"n_rows={len(rows)} n_steady={len(steady)} shared_extract={shared}")
print(f"total_med={med('total_ms'):.3f} total_p95={p95('total_ms'):.3f} comb_med={med('init_ms')+med('match_ms'):.3f}")
print(f"n_feats_med={med('n_feats'):.1f} n_matches_med={med('n_matches'):.1f} n_init_excl_med={med('n_init_excl'):.1f}")
print(f"n_orb_extract_med={med('n_orb_extract'):.1f} n_match_cands_med={med('n_match_cands'):.1f}")
if steady:
  print(f"steady_span_s={(float(steady[-1]['mono_ms'])-float(steady[0]['mono_ms']))/1000:.1f}")
PY
fi
