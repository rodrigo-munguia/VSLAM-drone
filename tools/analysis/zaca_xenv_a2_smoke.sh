#!/usr/bin/env bash
# VSLAM-XENV-A2 short operational smoke (keep flight short).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
EVID="$ROOT/docs/evidence/vslam_xenv_a2"
mkdir -p "$EVID/screenshots"
export WEBOTS_HOME="${WEBOTS_HOME:-/usr/local/webots}"

WBT="$ROOT/src/webot_package/worlds/zaca/zaca_aerial.wbt"
if [[ ! -f "$WBT" ]]; then
  python3 "$ROOT/src/webot_package/worlds/zaca/build_zaca_webots_world.py" --force
fi

echo "=== Webots batch load check ==="
timeout 45s webots --mode=fast --minimize --batch --stdout --stderr "$WBT" \
  >"$EVID/webots_batch_load.log" 2>&1 || true

if grep -qiE 'error|fatal|failed' "$EVID/webots_batch_load.log"; then
  echo "WARN: see $EVID/webots_batch_load.log for Webots messages"
fi

echo "=== colcon build webot_package ==="
cd "$ROOT"
if [[ -f install/setup.bash ]]; then
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  colcon build --packages-select webot_package --cmake-args -DCMAKE_BUILD_TYPE=Release
  source install/setup.bash
else
  source /opt/ros/jazzy/setup.bash 2>/dev/null || true
  colcon build --packages-select webot_package --cmake-args -DCMAKE_BUILD_TYPE=Release
  source install/setup.bash
fi

WBT_INSTALL="$(ros2 pkg prefix webot_package)/share/webot_package/worlds/zaca/zaca_aerial.wbt"
test -f "$WBT_INSTALL"

echo "=== ROS smoke launch (manual duration cap) ==="
LOG="$EVID/smoke_launch.log"
./launch/stacks/webots_quad_laser.sh \
  --world zaca/zaca_aerial.wbt \
  --control-plan "$ROOT/config/missions/legacy/control_plan_zaca_xenv_a2_smoke.txt" \
  --auto-start-plan true \
  2>&1 | tee "$LOG" &
LPID=$!
sleep 90
kill $LPID 2>/dev/null || true
wait $LPID 2>/dev/null || true

echo "Smoke log: $LOG"