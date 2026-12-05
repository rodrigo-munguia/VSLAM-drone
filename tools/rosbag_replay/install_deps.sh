#!/usr/bin/env bash
# Install ROS 2 Jazzy rosbag2 dependencies for the replay validator.
set -euo pipefail
if ! command -v apt-get >/dev/null 2>&1; then
  echo "apt-get not available; install rosbag2 packages manually." >&2
  exit 1
fi
PKGS=(
  ros-jazzy-rosbag2
  ros-jazzy-rosbag2-py
  ros-jazzy-rosbag2-storage-mcap
  ros-jazzy-rosbag2-storage-sqlite3
  ros-jazzy-rosbag2-storage-default-plugins
)
echo "Requires sudo. Installing: ${PKGS[*]}"
sudo apt-get update
sudo apt-get install -y "${PKGS[@]}"
echo "Done. Run: source /opt/ros/jazzy/setup.bash"