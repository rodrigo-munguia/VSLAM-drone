#!/usr/bin/env bash
# Build and run B0 (netlib) / B1 (OpenBLAS 1-thread) / optional B2/B3 kernel benches.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
EV="$ROOT/docs/evidence/lslam-perf-i2"
TMP="$ROOT/artifacts/tmp/lslam-perf-i2"
OBLIB="$TMP/openblas-prefix/usr/lib/x86_64-linux-gnu/openblas-pthread"
BIN="$TMP/benches/backend_kernel_bench"
EQ="$TMP/benches/numerical_equiv"
mkdir -p "$TMP/benches" "$EV/tables" "$EV/logs"

CXXFLAGS=(-O2 -DNDEBUG -std=c++17 -DARMA_DONT_USE_WRAPPER -DARMA_USE_BLAS -DARMA_USE_LAPACK)
SRCS=(
  "$EV/scripts/backend_kernel_bench.cpp"
  "$ROOT/src/localslam/src/ekf_visual_batch_block.cpp"
  "$ROOT/src/localslam/src/ekf_visual_hyp_block.cpp"
)
g++ "${CXXFLAGS[@]}" "${SRCS[@]}" -I "$ROOT/src/localslam/src" -o "$BIN" -lblas -llapack
g++ "${CXXFLAGS[@]}" \
  "$EV/scripts/numerical_equiv.cpp" \
  "$ROOT/src/localslam/src/ekf_visual_batch_block.cpp" \
  "$ROOT/src/localslam/src/ekf_visual_hyp_block.cpp" \
  -I "$ROOT/src/localslam/src" -o "$EQ" -lblas -llapack

echo "=== B0 netlib maps ===" | tee "$EV/logs/bench_runtime_maps.txt"
"$BIN" "$EV/tables/kernel_scaling_b0.csv" netlib 40 | tee "$EV/logs/kernel_bench_b0.txt"
# Capture maps while running a tiny companion
cat /proc/self/maps 2>/dev/null | true
ldd "$BIN" | tee -a "$EV/logs/bench_runtime_maps.txt"
# Verify loaded libs for B0 child
python3 - <<'PY' | tee -a "$EV/logs/bench_runtime_maps.txt"
import os, subprocess, time
# already ran; just note system blas
print("system_blas", os.path.realpath("/usr/lib/x86_64-linux-gnu/libblas.so.3"))
print("system_lapack", os.path.realpath("/usr/lib/x86_64-linux-gnu/liblapack.so.3"))
PY

echo "=== B1 OpenBLAS threads=1 ===" | tee "$EV/logs/kernel_bench_b1.txt"
export LD_LIBRARY_PATH="$OBLIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OPENBLAS_NUM_THREADS=1
export GOTO_NUM_THREADS=1
export OMP_NUM_THREADS=1
# Confirm thread count via probe
"$TMP/benches/openblas_probe2" | tee -a "$EV/logs/kernel_bench_b1.txt"
ldd "$BIN" | tee -a "$EV/logs/bench_runtime_maps.txt"
"$BIN" "$EV/tables/kernel_scaling_b1.csv" openblas1 40 | tee -a "$EV/logs/kernel_bench_b1.txt"

echo "=== optional B2/B3 subset ==="
for T in 2 4; do
  export OPENBLAS_NUM_THREADS=$T GOTO_NUM_THREADS=$T OMP_NUM_THREADS=$T
  "$TMP/benches/openblas_probe2" | tee "$EV/logs/kernel_bench_b${T}.txt"
  # subset: only write with label; full loop still runs but OK for info
  "$BIN" "$EV/tables/kernel_scaling_b${T}.csv" "openblas${T}" 20 | tee -a "$EV/logs/kernel_bench_b${T}.txt"
done

# Numerical dumps
unset LD_LIBRARY_PATH OPENBLAS_NUM_THREADS GOTO_NUM_THREADS OMP_NUM_THREADS
# restore clean for B0 dump — re-exec without openblas path
env -u LD_LIBRARY_PATH -u OPENBLAS_NUM_THREADS -u GOTO_NUM_THREADS -u OMP_NUM_THREADS \
  "$EQ" "$EV/tables/equiv_dump_b0.csv" | tee "$EV/logs/equiv_b0.txt"
LD_LIBRARY_PATH="$OBLIB" OPENBLAS_NUM_THREADS=1 GOTO_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  "$EQ" "$EV/tables/equiv_dump_b1.csv" | tee "$EV/logs/equiv_b1.txt"
python3 "$EV/scripts/compare_equiv.py" \
  "$EV/tables/equiv_dump_b0.csv" "$EV/tables/equiv_dump_b1.csv" \
  "$EV/tables/numerical_equivalence.csv" | tee "$EV/logs/equiv_compare.txt"

# Verify system alternatives unchanged
{
  echo "=== alternatives post-bench ==="
  update-alternatives --display libblas.so.3-x86_64-linux-gnu 2>/dev/null | head -6
  readlink -f /usr/lib/x86_64-linux-gnu/libblas.so.3
} | tee "$EV/logs/alts_after_bench.txt"

echo "DONE benches"
