#!/usr/bin/env bash
# webots_vmt_benchmark — integrated VMT Webots visual-validation stack (A8a3).
#
# Coordinates: mission_runner (--ros-payload) + vmt_node + vmt_benchmark_viz + optional RViz.
# Does NOT launch LocalSLAM, GlobalSLAM, or NAM.
#
# Defaults: ideal navigation (slam-sensors-vmt-nav-zero), oval mission, render+realtime.
# Short smoke: --smoke (camera-smoke mission). Noisy nav: --nav noisy.
#
# Usage:
#   ./launch/stacks/webots_vmt_benchmark.sh
#   ./launch/stacks/webots_vmt_benchmark.sh --smoke --no-rviz
#   ./launch/stacks/webots_vmt_benchmark.sh --nav noisy --mode fast --no-rendering
set -euo pipefail

STACKS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$STACKS_DIR/../.." && pwd)"
cd "$ROOT"

FIXTURES="${ROOT}/docs/fixtures/vmt-benchmark-a8a2"
MISSION_OVAL="${FIXTURES}/vmt-oval-3lap.mission.json"
MISSION_SMOKE="${FIXTURES}/vmt-camera-smoke.mission.json"
PROFILE="${FIXTURES}/vmt-tangent-3.profile.json"
VMT_PARAMS_SRC="${ROOT}/src/vmt/config/vmt_benchmark_params.yaml"
RVIZ_CFG_SRC="${ROOT}/src/vmt/config/vmt_benchmark.rviz"

MISSION="$MISSION_OVAL"
SENSORS="slam-sensors-vmt-nav-zero"
NAV_LABEL="ideal"
MODE="realtime"
RENDER=1
RVIZ=1
SMOKE=0
OUTPUT_DIR=""
VMT_OVERLAY=""
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}"
EXTRA_MR=()

usage() {
  cat <<EOF
Usage: $(basename "$0") [options]

  --smoke              Camera-smoke mission (bounded visual validation)
  --nav ideal|noisy    Navigation profile (default: ideal / zero-noise)
  --vmt-overlay FILE   VMT parameter YAML loaded after the benchmark parameters,
                       e.g. src/vmt/config/vmt_noisy_nav_overlay.yaml (default: none;
                       --nav noisy does not select one)
                       vmt_action_control_overlay.yaml starts VMT stopped.
                       Guide: docs/guides/vmt-usage.md
  --mode realtime|fast Mission runner mode (default: realtime for observation)
  --render / --no-rendering
  --rviz / --no-rviz   Start RViz with vmt_benchmark.rviz (default: on)
  --output-dir DIR     Runtime artifacts (default: artifacts/runtime/vmt-benchmark-<ts>)
  --ros-domain-id N    ROS_DOMAIN_ID (default: ${ROS_DOMAIN_ID})
  -h, --help

Environment: sources /opt/ros/jazzy and install/setup.bash when present.
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --smoke) SMOKE=1; shift ;;
    --nav)
      case "${2:-}" in
        ideal) SENSORS="slam-sensors-vmt-nav-zero"; NAV_LABEL="ideal" ;;
        noisy) SENSORS="slam-sensors-vmt-nav"; NAV_LABEL="noisy" ;;
        *) echo "error: --nav must be ideal|noisy" >&2; exit 2 ;;
      esac
      shift 2
      ;;
    --nav=*)
      v="${1#--nav=}"
      case "$v" in
        ideal) SENSORS="slam-sensors-vmt-nav-zero"; NAV_LABEL="ideal" ;;
        noisy) SENSORS="slam-sensors-vmt-nav"; NAV_LABEL="noisy" ;;
        *) echo "error: --nav must be ideal|noisy" >&2; exit 2 ;;
      esac
      shift
      ;;
    --mode)
      MODE="${2:?}"; shift 2
      ;;
    --mode=*) MODE="${1#--mode=}"; shift ;;
    --render) RENDER=1; shift ;;
    --no-rendering) RENDER=0; shift ;;
    --rviz) RVIZ=1; shift ;;
    --no-rviz) RVIZ=0; shift ;;
    --vmt-overlay) VMT_OVERLAY="${2:?}"; shift 2 ;;
    --vmt-overlay=*) VMT_OVERLAY="${1#--vmt-overlay=}"; shift ;;
    --output-dir) OUTPUT_DIR="${2:?}"; shift 2 ;;
    --output-dir=*) OUTPUT_DIR="${1#--output-dir=}"; shift ;;
    --ros-domain-id) ROS_DOMAIN_ID="${2:?}"; shift 2 ;;
    --ros-domain-id=*) ROS_DOMAIN_ID="${1#--ros-domain-id=}"; shift ;;
    -h|--help) usage; exit 0 ;;
    *)
      EXTRA_MR+=("$1")
      shift
      ;;
  esac
done

if [[ "$MODE" != "realtime" && "$MODE" != "fast" ]]; then
  echo "error: --mode must be realtime|fast (got: $MODE)" >&2
  exit 2
fi

if [[ "$SMOKE" -eq 1 ]]; then
  MISSION="$MISSION_SMOKE"
fi

TS="$(date +%Y%m%d-%H%M%S)"
if [[ -z "$OUTPUT_DIR" ]]; then
  OUTPUT_DIR="${ROOT}/artifacts/runtime/vmt-benchmark-${TS}"
fi
mkdir -p "$OUTPUT_DIR"

for f in "$MISSION" "$PROFILE" "$VMT_PARAMS_SRC" "$RVIZ_CFG_SRC" ${VMT_OVERLAY:+"$VMT_OVERLAY"}; do
  if [[ ! -f "$f" ]]; then
    echo "error: missing required file: $f" >&2
    exit 1
  fi
done

# Prefer installed params/rviz when overlay is present; fall back to source tree.
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [[ -f "${ROOT}/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "${ROOT}/install/setup.bash"
fi
set -u
export ROS_DOMAIN_ID
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export PYTHONPATH="${ROOT}/src/webot_package:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1

VMT_PARAMS="$VMT_PARAMS_SRC"
RVIZ_CFG="$RVIZ_CFG_SRC"
if command -v ros2 >/dev/null 2>&1; then
  if VMT_SHARE="$(ros2 pkg prefix vmt 2>/dev/null)"; then
    if [[ -f "${VMT_SHARE}/share/vmt/config/vmt_benchmark_params.yaml" ]]; then
      VMT_PARAMS="${VMT_SHARE}/share/vmt/config/vmt_benchmark_params.yaml"
    fi
    if [[ -f "${VMT_SHARE}/share/vmt/config/vmt_benchmark.rviz" ]]; then
      RVIZ_CFG="${VMT_SHARE}/share/vmt/config/vmt_benchmark.rviz"
    fi
  fi
fi

if ! command -v ros2 >/dev/null 2>&1; then
  echo "error: ros2 not on PATH after sourcing" >&2
  exit 1
fi
if ! ros2 pkg prefix vmt >/dev/null 2>&1; then
  echo "error: package vmt not found. Build: colcon build --packages-select vmt webot_package" >&2
  exit 1
fi
if [[ "$RVIZ" -eq 1 ]]; then
  if ! ros2 pkg prefix rviz2 >/dev/null 2>&1; then
    echo "error: rviz2 not available; install ros-jazzy-rviz2 or pass --no-rviz" >&2
    exit 1
  fi
fi

MR_ARGS=(
  --platform multirotor
  --mission "$MISSION"
  --profile "$PROFILE"
  --configuration mc-continuous
  --executor velocity
  --environment vmt_benchmark/vmt_oval.wbt
  --payload slam-rigid
  --sensors "$SENSORS"
  --ros-payload
  --mode "$MODE"
  --log "${OUTPUT_DIR}/flight.jsonl"
)
if [[ "$RENDER" -eq 1 ]]; then
  MR_ARGS+=(--render)
else
  MR_ARGS+=(--no-rendering)
fi
MR_ARGS+=("${EXTRA_MR[@]}")

echo "webots_vmt_benchmark: nav=$NAV_LABEL sensors=$SENSORS mode=$MODE render=$RENDER rviz=$RVIZ"
echo "  mission=$MISSION"
echo "  output=$OUTPUT_DIR"
echo "  domain=$ROS_DOMAIN_ID"
echo "  vmt_params=$VMT_PARAMS"
echo "  vmt_overlay=${VMT_OVERLAY:-none}"

PIDS=()
cleanup() {
  local pid
  for pid in "${PIDS[@]:-}"; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill "$pid" 2>/dev/null || true
    fi
  done
  # Allow graceful exit; then force.
  sleep 1
  for pid in "${PIDS[@]:-}"; do
    if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
      kill -9 "$pid" 2>/dev/null || true
    fi
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

ros2 launch vmt vmt_benchmark.launch.py \
  params_file:="$VMT_PARAMS" \
  overlay_params_file:="${VMT_OVERLAY:-$VMT_PARAMS}" \
  use_sim_time:=true \
  >"${OUTPUT_DIR}/vmt_node.log" 2>&1 &
PIDS+=($!)

python3 -m webot_package.vmt_benchmark_viz \
  --mission "$MISSION" \
  --marker-side-length-m 1.5 \
  --frame-id odom \
  --ros-args -p use_sim_time:=true \
  >"${OUTPUT_DIR}/vmt_benchmark_viz.log" 2>&1 &
PIDS+=($!)

if [[ "$RVIZ" -eq 1 ]]; then
  rviz2 -d "$RVIZ_CFG" --ros-args -p use_sim_time:=true \
    >"${OUTPUT_DIR}/rviz.log" 2>&1 &
  PIDS+=($!)
fi

# Brief settle before Webots floods /clock.
sleep 2

python3 -m webot_package.mission_runner "${MR_ARGS[@]}" \
  >"${OUTPUT_DIR}/mission.log" 2>&1 &
MR_PID=$!
PIDS+=("$MR_PID")

echo "webots_vmt_benchmark: running (mission pid=$MR_PID). Ctrl-C stops all owned processes."
set +e
wait "$MR_PID"
MR_RC=$?
set -e
echo "webots_vmt_benchmark: mission finished rc=$MR_RC logs=$OUTPUT_DIR"
exit "$MR_RC"
