#!/usr/bin/env bash
# Verify LocalSLAM BLAS selection / threading without starting the estimator.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# shellcheck source=tools/ensure_localslam_blas.sh
source "$ROOT/tools/ensure_localslam_blas.sh"

mode="${1:-${LSLAM_BLAS_BACKEND:-auto}}"
export LSLAM_BLAS_BACKEND="$mode"
unset EKF_LOCALSLAM_BLAS_CONFIGURED EKF_LOCALSLAM_BLAS_MODE
ekf_ensure_localslam_blas

echo "requested=${LSLAM_BLAS_REQUESTED:-}"
echo "effective=${LSLAM_BLAS_EFFECTIVE:-}"
echo "fallback=${LSLAM_BLAS_FALLBACK:-0}"
echo "OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-}"
echo "libdir=${LSLAM_OPENBLAS_RESOLVED_LIBDIR:-}"
echo "LD_LIBRARY_PATH_head=$(echo "${LD_LIBRARY_PATH:-}" | cut -d: -f1-3)"

# Resolve SONAMEs under current LD_LIBRARY_PATH
python3 - <<'PY'
import ctypes.util, os
for name in ("blas", "lapack", "openblas"):
    p = ctypes.util.find_library(name)
    print(f"find_library({name})={p}")
PY

if [[ "${LSLAM_BLAS_EFFECTIVE:-}" == "openblas" && -n "${LSLAM_OPENBLAS_RESOLVED_LIBDIR:-}" ]]; then
  ls -la "${LSLAM_OPENBLAS_RESOLVED_LIBDIR}"/libopenblas.so* 2>/dev/null | head -5 || true
fi
