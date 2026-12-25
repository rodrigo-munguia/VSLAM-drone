#!/usr/bin/env bash
# Download and extract libopenblas0-pthread into repo-local deps/ (no sudo).
# Preferred production path remains: sudo apt-get install libopenblas0-pthread
# This script is for hosts where privileged install is unavailable.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST="${1:-$ROOT/deps/openblas-pthread}"
TMP="$ROOT/artifacts/tmp/openblas-setup-$$"
mkdir -p "$TMP" "$(dirname "$DEST")"

echo "Fetching libopenblas0-pthread (apt-get download, no install)..."
(
  cd "$TMP"
  apt-get download libopenblas0-pthread
  deb=(libopenblas0-pthread_*.deb)
  dpkg-deb -x "${deb[0]}" extract
)

triplet="$(dpkg-architecture -qDEB_HOST_MULTIARCH 2>/dev/null || echo x86_64-linux-gnu)"
src="$TMP/extract/usr/lib/${triplet}/openblas-pthread"
if [[ ! -d "$src" ]]; then
  # Fallback: find any openblas-pthread tree in the extract
  src="$(find "$TMP/extract" -type d -name 'openblas-pthread' | head -1 || true)"
fi
if [[ -z "$src" || ! -d "$src" ]]; then
  echo "error: openblas-pthread directory not found in package" >&2
  rm -rf "$TMP"
  exit 1
fi

rm -rf "$DEST"
mkdir -p "$(dirname "$DEST")"
cp -a "$src" "$DEST"
rm -rf "$TMP"

echo "Installed OpenBLAS shared libs to: $DEST"
echo "Use:"
echo "  export LSLAM_OPENBLAS_LIBDIR=$DEST"
echo "  source tools/ensure_localslam_blas.sh && ekf_ensure_localslam_blas"
echo "Or rely on auto-discovery of \$REPO/deps/openblas-pthread after wiring ROOT."
ls -la "$DEST"/libopenblas.so* | head
