#!/usr/bin/env bash
# Builds the workspace and starts the lawn world with the ROSbot XL and RViz.
#
#   ./run_lawn.sh
#   ./run_lawn.sh show_rviz:=False x:=1.0     (extra args go to lawn.launch.py)
#
# Ctrl-C stops everything.
#
# Ubuntu / WSL / Docker: needs ROS 2 Jazzy in /opt/ros/jazzy.
# macOS: needs a pixi ROS 2 Jazzy workspace, ~/ros2_jazzy by default (set ROS_PIXI_DIR to change).
set -eo pipefail
cd "$(dirname "$0")"

if ! command -v ros2 >/dev/null; then
  pixi_dir="${ROS_PIXI_DIR:-$HOME/ros2_jazzy}"
  if [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
  elif [ "$(uname)" = Darwin ] && [ -f "$pixi_dir/pixi.toml" ]; then
    exec pixi run --manifest-path "$pixi_dir/pixi.toml" bash "$PWD/run_lawn.sh" "$@"
  else
    echo "ROS 2 Jazzy not found. See README.md for setup." >&2
    exit 1
  fi
fi

colcon build --symlink-install
source install/setup.bash

if [ "$(uname)" != Darwin ]; then
  exec ros2 launch roomba_sensors lawn.launch.py "$@"
fi

# On macOS the Gazebo window has to be its own process. It waits for the server to come up.
# ros2 launch stays in the foreground: it only shuts its nodes down on Ctrl-C.
gz sim -g &
gui_pid=$!
trap 'kill $gui_pid 2>/dev/null' EXIT
ros2 launch roomba_sensors lawn.launch.py headless:=True "$@"
