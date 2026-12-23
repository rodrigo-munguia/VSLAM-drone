#!/usr/bin/env bash
# LEGACY compatibility wrapper → webots_quad_integrated.sh.
# Prefer ./launch/stacks/webots_quad_laser.sh or webots_quad_integrated.sh.
set -euo pipefail
STACKS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export EKF_INSTALL_BASE="${EKF_INSTALL_BASE:-install}"
exec "$STACKS_DIR/webots_quad_integrated.sh" "$@"
