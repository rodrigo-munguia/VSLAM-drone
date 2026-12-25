# shellcheck shell=bash
# Process-scoped LocalSLAM BLAS/LAPACK backend selection (OpenBLAS preferred).
#
# Usage (from repo root or any caller with ROOT):
#   # shellcheck source=tools/ensure_localslam_blas.sh
#   source "$ROOT/tools/ensure_localslam_blas.sh"
#   ekf_ensure_localslam_blas   # exit 1 when required OpenBLAS is missing
#
# Logical modes via LSLAM_BLAS_BACKEND (default: auto):
#   auto     — prefer OpenBLAS when discoverable; else system/netlib + warn
#   openblas — require OpenBLAS; fail clearly if unavailable
#   system   — use system BLAS/LAPACK (typically netlib); do not prepend OpenBLAS
#
# Optional:
#   LSLAM_OPENBLAS_LIBDIR — explicit directory containing libopenblas.so*
#                           (or libblas.so.3 from the OpenBLAS package layout)
#
# Always enforces single-threaded numerical workers for OpenBLAS/OpenMP when
# configuring (OPENBLAS_NUM_THREADS=GOTO_NUM_THREADS=OMP_NUM_THREADS=1).
# Does not change system-wide update-alternatives.
# Does not depend on artifacts/tmp experimental extracts.
# Idempotent (EKF_LOCALSLAM_BLAS_CONFIGURED).

ekf_localslam_blas_strip_openblas_from_ld() {
  local out="" entry
  local IFS=':'
  # shellcheck disable=SC2086
  for entry in ${LD_LIBRARY_PATH:-}; do
    [[ -z "$entry" ]] && continue
    case "$entry" in
      *openblas*) continue ;;
    esac
    if [[ -z "$out" ]]; then
      out="$entry"
    else
      out="${out}:${entry}"
    fi
  done
  export LD_LIBRARY_PATH="$out"
}

ekf_localslam_blas_set_single_thread() {
  export OPENBLAS_NUM_THREADS=1
  export GOTO_NUM_THREADS=1
  export OMP_NUM_THREADS=1
}

ekf_localslam_blas_triplet() {
  if command -v dpkg-architecture >/dev/null 2>&1; then
    dpkg-architecture -qDEB_HOST_MULTIARCH 2>/dev/null && return 0
  fi
  case "$(uname -m)" in
    x86_64) echo "x86_64-linux-gnu" ;;
    aarch64|arm64) echo "aarch64-linux-gnu" ;;
    armv7l) echo "arm-linux-gnueabihf" ;;
    *) echo "$(uname -m)-linux-gnu" ;;
  esac
}

ekf_localslam_blas_dir_has_openblas() {
  local d="$1"
  [[ -n "$d" && -d "$d" ]] || return 1
  [[ -e "$d/libopenblas.so" || -e "$d/libopenblas.so.0" ||
     -e "$d/libopenblasp-r0.3.26.so" ]] && return 0
  # Debian openblas-pthread layout also ships libblas.so.3 in the same dir.
  if [[ -e "$d/libblas.so.3" ]] && ls "$d"/libopenblas* >/dev/null 2>&1; then
    return 0
  fi
  return 1
}

ekf_localslam_blas_discover_openblas_dir() {
  local d triplet root
  if [[ -n "${LSLAM_OPENBLAS_LIBDIR:-}" ]]; then
    d="${LSLAM_OPENBLAS_LIBDIR}"
    if ekf_localslam_blas_dir_has_openblas "$d"; then
      (cd "$d" && pwd)
      return 0
    fi
    echo "error: LSLAM_OPENBLAS_LIBDIR set but OpenBLAS not found in: $d" >&2
    return 1
  fi

  triplet="$(ekf_localslam_blas_triplet)"
  root="${EKF_REPO_ROOT:-${LOCALSLAM_REPO_ROOT:-}}"
  for d in \
    "/usr/lib/${triplet}/openblas-pthread" \
    "/usr/lib/${triplet}/openblas-openmp" \
    "/usr/lib/${triplet}/openblas-serial" \
    "/usr/lib/openblas-pthread" \
    "/usr/lib/openblas" \
    "${root:+$root/deps/openblas-pthread}" \
    "${HOME}/.local/lib/${triplet}/openblas-pthread" \
    "${HOME}/.local/lib/openblas-pthread"; do
    [[ -z "$d" ]] && continue
    if ekf_localslam_blas_dir_has_openblas "$d"; then
      (cd "$d" && pwd)
      return 0
    fi
  done

  if command -v pkg-config >/dev/null 2>&1; then
    local pc
    pc="$(pkg-config --variable=libdir openblas 2>/dev/null || true)"
    if ekf_localslam_blas_dir_has_openblas "$pc"; then
      (cd "$pc" && pwd)
      return 0
    fi
    if ekf_localslam_blas_dir_has_openblas "${pc}/openblas-pthread"; then
      (cd "${pc}/openblas-pthread" && pwd)
      return 0
    fi
  fi
  return 1
}

ekf_localslam_blas_prepend_dir() {
  local d="$1"
  d="$(cd "$d" && pwd)"
  export LD_LIBRARY_PATH="${d}${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
  export LSLAM_OPENBLAS_RESOLVED_LIBDIR="$d"
}

ekf_ensure_localslam_blas() {
  local mode="${LSLAM_BLAS_BACKEND:-auto}"
  mode="$(printf '%s' "$mode" | tr '[:upper:]' '[:lower:]')"

  case "$mode" in
    auto|openblas|system) ;;
    *)
      echo "error: LSLAM_BLAS_BACKEND must be auto|openblas|system (got: $mode)" >&2
      return 1
      ;;
  esac

  if [[ "${EKF_LOCALSLAM_BLAS_CONFIGURED:-}" == "1" &&
        "${EKF_LOCALSLAM_BLAS_MODE:-}" == "$mode" ]]; then
    return 0
  fi

  export LSLAM_BLAS_BACKEND="$mode"
  export LSLAM_BLAS_REQUESTED="$mode"
  unset LSLAM_BLAS_FALLBACK LSLAM_OPENBLAS_RESOLVED_LIBDIR

  # Always prefer single-thread numerical workers in LocalSLAM processes.
  ekf_localslam_blas_set_single_thread

  if [[ "$mode" == "system" ]]; then
    ekf_localslam_blas_strip_openblas_from_ld
    export LSLAM_BLAS_EFFECTIVE="system"
    export EKF_LOCALSLAM_BLAS_CONFIGURED=1
    export EKF_LOCALSLAM_BLAS_MODE="$mode"
    echo "localslam_blas: requested=system effective=system threads=1" >&2
    return 0
  fi

  local obdir=""
  if obdir="$(ekf_localslam_blas_discover_openblas_dir)"; then
    ekf_localslam_blas_strip_openblas_from_ld
    ekf_localslam_blas_prepend_dir "$obdir"
    export LSLAM_BLAS_EFFECTIVE="openblas"
    export EKF_LOCALSLAM_BLAS_CONFIGURED=1
    export EKF_LOCALSLAM_BLAS_MODE="$mode"
    echo "localslam_blas: requested=$mode effective=openblas libdir=$obdir threads=1" >&2
    return 0
  fi

  if [[ "$mode" == "openblas" ]]; then
    echo "error: OpenBLAS required (LSLAM_BLAS_BACKEND=openblas) but not found." >&2
    echo "  Install (Debian/Ubuntu x86_64 or arm64):" >&2
    echo "    sudo apt-get install -y libopenblas0-pthread" >&2
    echo "  Or set LSLAM_OPENBLAS_LIBDIR to a directory with libopenblas.so*." >&2
    return 1
  fi

  # auto fallback
  ekf_localslam_blas_strip_openblas_from_ld
  export LSLAM_BLAS_EFFECTIVE="system"
  export LSLAM_BLAS_FALLBACK="1"
  export EKF_LOCALSLAM_BLAS_CONFIGURED=1
  export EKF_LOCALSLAM_BLAS_MODE="$mode"
  echo "localslam_blas: requested=auto effective=system (OpenBLAS unavailable; fallback) threads=1" >&2
  return 0
}
