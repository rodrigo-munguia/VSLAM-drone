#!/usr/bin/env bash
# Resumable batch sync: SharePoint folder → /media/rmung/DATA (one subfolder at a time).
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export PATH="${HOME}/.local/bin:${PATH}"

REMOTE_NAME="${RCLONE_REMOTE:-softserve_onedrive}"
# After `rclone lsd`, set this to the path of the published folder (no leading slash).
REMOTE_PATH="${RCLONE_REMOTE_PATH:-sites/RAAGInternalProject-DroneAccelerator/Shared Documents/datasets/ros2-uav-slam-dataset-1.0.0/ros2-uav-slam-datasets-20261207}"
DEST_ROOT="${DEST_ROOT:-/media/rmung/DATA/ros2-uav-slam-datasets-20261207}"

LIST_ONLY=0
ONLY=""
DRY_RUN=0

usage() {
  sed -n '2,20p' "$0" | sed 's/^# //'
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --list-only) LIST_ONLY=1; shift ;;
    --dry-run) DRY_RUN=1; shift ;;
    --only) ONLY="${2:-}"; shift 2 ;;
    --remote) REMOTE_NAME="${2:-}"; shift 2 ;;
    --remote-path) REMOTE_PATH="${2:-}"; shift 2 ;;
    --dest) DEST_ROOT="${2:-}"; shift 2 ;;
    *) echo "Unknown option: $1" >&2; usage; exit 2 ;;
  esac
done

if ! command -v rclone >/dev/null 2>&1; then
  echo "rclone not found. Install: curl + unzip from https://rclone.org/downloads/ into ~/.local/bin" >&2
  exit 1
fi

if [[ ! -d "${DEST_ROOT}" ]]; then
  mkdir -p "${DEST_ROOT}"
fi

REMOTE_SPEC="${REMOTE_NAME}:${REMOTE_PATH}"
echo "Remote:  ${REMOTE_SPEC}"
echo "Dest:    ${DEST_ROOT}"
echo ""

entries=()
while IFS= read -r line; do
  [[ -n "$line" ]] && entries+=("$line")
done < <(rclone lsf "${REMOTE_SPEC}" --dirs-only --max-depth 1 2>/dev/null || true)

if [[ ${#entries[@]} -eq 0 ]]; then
  echo "Could not list folders under ${REMOTE_SPEC}." >&2
  echo "1) Run: rclone config reconnect ${REMOTE_NAME}:" >&2
  echo "2) Fix REMOTE_PATH (see tools/dataset_sync/README.md)" >&2
  echo "3) Or: rclone lsd ${REMOTE_NAME}: | head" >&2
  exit 1
fi

echo "Datasets (${#entries[@]}):"
for name in "${entries[@]}"; do
  name="${name%/}"
  echo "  - ${name}"
done
echo ""

if [[ ${LIST_ONLY} -eq 1 ]]; then
  exit 0
fi

rclone_flags=(
  --transfers 2
  --checkers 4
  --retries 10
  --low-level-retries 10
  --stats-one-line
  --stats 30s
  --progress
  --create-empty-src-dirs
)

[[ ${DRY_RUN} -eq 1 ]] && rclone_flags+=(--dry-run)

for name in "${entries[@]}"; do
  name="${name%/}"
  if [[ -n "${ONLY}" && "${name}" != "${ONLY}" ]]; then
    continue
  fi
  src="${REMOTE_SPEC}/${name}"
  dst="${DEST_ROOT}/${name}"
  echo "========== $(date -Iseconds)  START  ${name} =========="
  mkdir -p "${dst}"
  rclone copy "${src}" "${dst}" "${rclone_flags[@]}"
  echo "========== $(date -Iseconds)  DONE   ${name} =========="
  echo ""
done

echo "Batch complete under ${DEST_ROOT}"