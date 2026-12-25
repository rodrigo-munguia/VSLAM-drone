#!/usr/bin/env bash
# LSLAM-PERF-I3a C1 focused operational smoke (OpenBLAS×1, quaternion).
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
cd "$ROOT"
OUT="$ROOT/artifacts/experiments/lslam-perf-i3a/C1-QUAD"
mkdir -p "$OUT" "$OUT/ros-logs"
export EKF_REPO_ROOT="$ROOT"
# Force OpenBLAS×1 for C1 (ignore inherited LSLAM_BLAS_BACKEND=system).
export LSLAM_BLAS_BACKEND=openblas
unset EKF_LOCALSLAM_BLAS_CONFIGURED EKF_LOCALSLAM_BLAS_MODE
unset LSLAM_BLAS_EFFECTIVE LSLAM_BLAS_FALLBACK LSLAM_OPENBLAS_RESOLVED_LIBDIR
# Drop any prior OpenBLAS/system pollution from the parent shell.
export LD_LIBRARY_PATH=$(echo "${LD_LIBRARY_PATH:-}" | tr ':' '\n' | grep -v openblas | paste -sd:)
# shellcheck source=tools/ensure_localslam_blas.sh
source "$ROOT/tools/ensure_localslam_blas.sh"
ekf_ensure_localslam_blas 2> "$OUT/blas_ensure.txt"
cat "$OUT/blas_ensure.txt"

source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR="$OUT/ros-logs"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((170 + RANDOM % 20))}"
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

{
  echo "blas_effective=${LSLAM_BLAS_EFFECTIVE}"
  echo "blas_libdir=${LSLAM_OPENBLAS_RESOLVED_LIBDIR:-}"
  echo "OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-}"
  echo "LD_LIBRARY_PATH_head=$(echo "${LD_LIBRARY_PATH:-}" | cut -d: -f1)"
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
  kill -INT "$observer" "$container" 2>/dev/null || true
  sleep 2
  kill -TERM "$observer" "$container" 2>/dev/null || true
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

rg -n 'Numerical backend|OpenBLAS config|localslam_blas' "$OUT/components.log" \
  | tee -a "$OUT/run_meta.txt" || true

sleep 3
bash docs/evidence/lslam-quat-a8/capture_oval.sh "$OUT/dataset" multirotor
echo "smoke_done utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)" | tee -a "$OUT/run_meta.txt"

if [[ -f "$OUT/visual.csv" ]]; then
  SMOKE_VISUAL_CSV="$OUT/visual.csv" python3 - <<'PY' | tee -a "$OUT/run_meta.txt"
import csv, statistics, os
from pathlib import Path
rows = list(csv.DictReader(Path(os.environ["SMOKE_VISUAL_CSV"]).open()))
steady = [
    r for r in rows
    if float(r.get("n_feats") or 0) >= 50 and float(r.get("accepted") or 0) > 0
]
def med(k):
    v = [float(r[k]) for r in steady if r.get(k)]
    return statistics.median(v) if v else float("nan")
print(
    f"n_steady={len(steady)} correct_med={med('correct_ms'):.3f} "
    f"total_med={med('total_ms'):.3f}"
)
PY
fi
if [[ -f "$OUT/stage.csv" ]]; then
  SMOKE_STAGE_CSV="$OUT/stage.csv" python3 - <<'PY' | tee -a "$OUT/run_meta.txt"
import csv, statistics, os
from pathlib import Path
from collections import defaultdict
rows = list(csv.DictReader(Path(os.environ["SMOKE_STAGE_CSV"]).open()))
by = defaultdict(list)
for r in rows:
    by[r["stage"]].append(float(r["ms"]))
for stage in sorted(by):
    v = sorted(by[stage])
    med = v[len(v)//2]
    p95 = v[int(0.95*(len(v)-1))]
    print(f"stage={stage} n={len(v)} med={med:.4f} p95={p95:.4f} sum={sum(v):.2f}")
PY
fi
