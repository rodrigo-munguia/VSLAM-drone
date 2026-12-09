#!/usr/bin/env bash
# Resumable per-file downloads from manifest_urls.txt (direct HTTPS links).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MANIFEST="${MANIFEST:-${SCRIPT_DIR}/manifest_urls.txt}"
DEST_ROOT="${DEST_ROOT:-/media/rmung/DATA/ros2-uav-slam-datasets-20261207}"

if [[ ! -f "${MANIFEST}" ]]; then
  echo "Create ${MANIFEST} with one URL per line (optional: URL<TAB>subdir/file)" >&2
  exit 1
fi

mkdir -p "${DEST_ROOT}"

while IFS= read -r line || [[ -n "$line" ]]; do
  line="${line%%#*}"
  line="$(echo "$line" | sed 's/^[[:space:]]*//;s/[[:space:]]*$//')"
  [[ -z "$line" ]] && continue
  url="${line%%$'\t'*}"
  relpath="${line#*$'\t'}"
  if [[ "$relpath" == "$line" ]]; then
    base="$(basename "${url%%\?*}")"
    relpath="${base}"
  fi
  out="${DEST_ROOT}/${relpath}"
  mkdir -p "$(dirname "$out")"
  echo "========== $(date -Iseconds)  ${relpath} =========="
  aria2c -c -x4 -s4 -k1M --file-allocation=none \
    --dir="$(dirname "$out")" --out="$(basename "$out")" \
    "$url"
done < "${MANIFEST}"

echo "Manifest batch complete under ${DEST_ROOT}"