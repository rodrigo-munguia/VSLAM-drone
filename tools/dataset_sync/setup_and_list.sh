#!/usr/bin/env bash
# One-time Microsoft login for rclone, then list dataset folders.
set -euo pipefail
export PATH="${HOME}/.local/bin:${PATH}"
REMOTE="${RCLONE_REMOTE:-softserve_onedrive}"

if ! command -v rclone >/dev/null; then
  echo "Install rclone to ~/.local/bin first (see README.md)" >&2
  exit 1
fi

mkdir -p "${HOME}/.config/rclone"
CONF="${HOME}/.config/rclone/rclone.conf"

if [[ ! -f "${CONF}" ]] || ! rclone listremotes | grep -qx "${REMOTE}:"; then
  echo ">>> Opening browser for SoftServe login (OneDrive / SharePoint)."
  echo ">>> Choose: Microsoft account → Work/school → complete sign-in."
  echo ">>> If prompted for device enrollment, finish that in the browser."
  rclone config create "${REMOTE}" onedrive \
    tenant=6c51c659-9d52-41af-81f7-dde16380e813 \
    token='{}' \
    drive_type=documentLibrary \
    2>/dev/null || true
  rclone config reconnect "${REMOTE}:"
fi

echo ""
echo ">>> Remotes:"
rclone listremotes
echo ""
echo ">>> Probe paths (first match wins):"
paths=(
  "sites/RAAGInternalProject-DroneAccelerator/Shared Documents/datasets/ros2-uav-slam-dataset-1.0.0/ros2-uav-slam-datasets-20261207"
  "Shared Documents/datasets/ros2-uav-slam-dataset-1.0.0/ros2-uav-slam-datasets-20261207"
)
for p in "${paths[@]}"; do
  echo "--- ${REMOTE}:${p}"
  if rclone lsf "${REMOTE}:${p}" --dirs-only --max-depth 1 2>/dev/null | head -5; then
  echo "(export RCLONE_REMOTE_PATH='${p}' before batch download)"
  exit 0
  fi
done

echo "Could not list folder. Run manually: rclone lsd ${REMOTE}: | head -30" >&2
exit 1