#!/usr/bin/env bash
# webots_quad_novelocity — integrated experiment, velocity-free LocalSLAM.
#
# Reuses webots_quad_integrated.sh. Default params:
#   <repo>/config/quad_params_no_velocity.yaml
#
# Explicit --params-file from the caller overrides that default.
set -euo pipefail

STACKS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$STACKS_DIR/../.." && pwd)"
LAUNCH2="${STACKS_DIR}/webots_quad_integrated.sh"
DEFAULT_PARAMS="${ROOT}/config/quad_params_no_velocity.yaml"

if [[ ! -x "$LAUNCH2" && ! -f "$LAUNCH2" ]]; then
  echo "error: integrated stack launcher not found at $LAUNCH2" >&2
  exit 1
fi
if [[ ! -f "$DEFAULT_PARAMS" ]]; then
  echo "error: default velocity-free YAML not found: $DEFAULT_PARAMS" >&2
  exit 1
fi

params_file_set=0
forward=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --params-file)
      if [[ $# -lt 2 ]]; then
        echo "error: --params-file requires a path argument" >&2
        exit 1
      fi
      forward+=(--params-file "$2")
      params_file_set=1
      shift 2
      ;;
    --params-file=*)
      forward+=("$1")
      params_file_set=1
      shift
      ;;
    *)
      forward+=("$1")
      shift
      ;;
  esac
done

if [[ "$params_file_set" -eq 0 ]]; then
  forward=(--params-file "$DEFAULT_PARAMS" "${forward[@]}")
fi

exec "$LAUNCH2" "${forward[@]}"
