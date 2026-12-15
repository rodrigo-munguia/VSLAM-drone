#!/usr/bin/env bash
set -eo pipefail
input=${1:?MCAP bag directory or capture script}
out=${2:?output directory}
enable=${3:?simulation enable time}
shift 3
mkdir -p "$out"
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_LOG_DIR="$out/ros-logs" ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-94}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LSLAM_VISUAL_PROFILE=1 LSLAM_VISUAL_PROFILE_PATH="$out/visual.csv"
export LSLAM_DATABUFFER_PROFILE_PATH="$out/databuffer.csv"
marker="$out/events.ready"
rm -f "$marker"
"$(ros2 pkg prefix rclcpp_components)/lib/rclcpp_components/component_container_mt" >"$out/components.log" 2>&1 &
container=$!
python3 docs/vslam-fw-a6a/observe.py "$out/events.jsonl" --enable-at "$enable" "$@" >"$out/observer.log" 2>&1 &
observer=$!
cleanup() {
    kill -INT "$observer" "$container" 2>/dev/null || true
    sleep 1
    kill -TERM "$observer" "$container" 2>/dev/null || true
    sleep 1
    kill -KILL "$observer" "$container" 2>/dev/null || true
    wait "$observer" "$container" 2>/dev/null || true
}
trap cleanup EXIT
for ((i=0; i<120; i++)); do
    [[ -f "$marker" ]] && break
    kill -0 "$observer"
    sleep .25
done
[[ -f "$marker" ]]
if [[ "${LIVE_CAPTURE:-0}" == 1 ]]; then
    bash "$input" "$out/dataset" "${LIVE_PLATFORM:-fixed}"
else
    playback_limit=()
    if [[ -n "${REPLAY_UNTIL:-}" ]]; then
        playback_limit=(--playback-until-sec "$REPLAY_UNTIL")
    fi
    timeout -s INT -k 5 "${REPLAY_TIMEOUT:-180}" ros2 bag play "$input" --delay 2         --rate "${REPLAY_RATE:-1}" "${playback_limit[@]}"
fi
sleep 2
if [[ -n "${PLOT2_SCREENSHOT:-}" ]]; then
    import -window 'SLAM output' "$PLOT2_SCREENSHOT"
fi
if [[ "${HOLD_PLOT:-0}" == 1 ]]; then
    read -r -p 'Press Enter to close plot2. '
fi
