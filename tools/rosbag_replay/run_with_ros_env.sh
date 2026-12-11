#!/usr/bin/env bash
# Source ROS + workspace overlay, then exec argv (no extra shell quoting).
# Optional overlay: _VSLAM_REPO_INSTALL / VSLAM_LOCALSLAM_SETUP points at an
# alternate install/setup.bash (e.g. UAV Accelerator slam_ws/install).
set -eo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
fi
OVERLAY="${_VSLAM_REPO_INSTALL:-${VSLAM_LOCALSLAM_SETUP:-}}"
if [[ -z "${OVERLAY}" ]]; then
  OVERLAY="${REPO_ROOT}/install/setup.bash"
fi
if [[ -f "${OVERLAY}" ]]; then
  set +u
  # shellcheck disable=SC1091
  source "${OVERLAY}"
  set -u
fi
exec "$@"