#!/usr/bin/env bash
# one-time setup of the mower on a Linux lab machine.
#   bash tools/lab/setup_lab.sh           # use system ROS 2 Jazzy if it has everything, else pixi
#   bash tools/lab/setup_lab.sh pixi      # force pixi (no sudo needed)
#   bash tools/lab/setup_lab.sh system    # force /opt/ros/jazzy
# safe to run again: it skips what is already done.
set -eo pipefail

LAB="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$LAB/../.." && pwd)"
DEPS_WS="${DEPS_WS:-$HOME/mower_deps_ws}"
MODE="${1:-auto}"
PKGS="depthai_descriptions husarion_components_description husarion_gz_worlds husarion_mecanum_drive_controller \
rosbot_controller rosbot_description rosbot_gazebo rosbot_joy rosbot_localization tf_namespace_bridge pointcloud_to_laserscan"
# pointcloud_to_laserscan is built from source (deps.repos), so it does not need to be installed.
# realsense2_description and zed_description are listed by husarion_components_description but only used
# by camera models this robot does not have, so they are not needed either.
NEEDED="slam_toolbox nav2_bringup robot_localization ros_gz_sim ros_gz_bridge gz_ros2_control \
xacro controller_manager joy teleop_twist_joy generate_parameter_library"

say() { echo -e "\n== $*"; }

system_ok() {
  [ -f /opt/ros/jazzy/setup.bash ] || return 1
  ( source /opt/ros/jazzy/setup.bash
    missing=""
    for p in $NEEDED; do ros2 pkg prefix "$p" >/dev/null 2>&1 || missing="$missing $p"; done
    command -v colcon >/dev/null || missing="$missing colcon"
    if [ -n "$missing" ]; then echo "system ROS is missing:$missing"; exit 1; fi )
}

# ---------------------------------------------------------------- 1. ROS 2 + Gazebo
if [ "$MODE" = "auto" ]; then
  if system_ok; then MODE=system; else MODE=pixi; fi
fi
say "using $MODE ROS 2 Jazzy"
if [ "$MODE" = "system" ]; then
  if ! system_ok; then
    echo "Install the missing packages (needs sudo), or run: bash tools/lab/setup_lab.sh pixi"
    echo "  sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-slam-toolbox ros-jazzy-navigation2 \\"
    echo "    ros-jazzy-nav2-bringup ros-jazzy-robot-localization ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \\"
    echo "    ros-jazzy-xacro ros-jazzy-joy ros-jazzy-teleop-twist-joy ros-jazzy-generate-parameter-library \\"
    echo "    python3-colcon-common-extensions"
    exit 1
  fi
else
  if [ ! -x "$HOME/.pixi/bin/pixi" ]; then
    say "installing pixi into ~/.pixi (no sudo)"
    curl -fsSL https://pixi.sh/install.sh | bash
  fi
  say "installing ROS 2 Jazzy + Gazebo with pixi (first time downloads a few GB)"
  "$HOME/.pixi/bin/pixi" install --manifest-path "$LAB/pixi.toml"
fi
echo "$MODE" > "$LAB/.mode"

# ---------------------------------------------------------------- 2. Husarion packages, pinned versions
say "getting the ROSbot XL packages into $DEPS_WS/src"
mkdir -p "$DEPS_WS/src"
python3 - "$LAB/deps.repos" > "$DEPS_WS/repos.txt" <<'EOF'
import re, sys
name = url = None
for line in open(sys.argv[1]):
    line = line.split('#')[0].rstrip()
    m = re.match(r'^  (\S+):$', line)
    if m:
        name = m.group(1)
    elif 'url:' in line:
        url = line.split('url:')[1].strip()
    elif 'version:' in line:
        print(name, url, line.split('version:')[1].strip())
EOF
while read -r name url commit; do
  dir="$DEPS_WS/src/$name"
  if [ ! -d "$dir/.git" ]; then git clone --quiet "$url" "$dir"; fi
  git -C "$dir" fetch --quiet --tags origin || true
  git -C "$dir" checkout --quiet "$commit"
  echo "  $name @ ${commit:0:7}"
done < "$DEPS_WS/repos.txt"

# the same two local changes as on the Mac
xacro="$DEPS_WS/src/husarion_components_description/urdf/luxonis_depthai.urdf.xacro"
sed -i.orig 's/frequency="30"/frequency="10"/' "$xacro"     # cameras at 10 Hz instead of 30
for p in rosbot rosbot_bringup rosbot_hardware_interfaces rosbot_moveit rosbot_utils; do
  touch "$DEPS_WS/src/rosbot_ros/$p/COLCON_IGNORE"                # hardware-only packages, not needed in sim
done

# ---------------------------------------------------------------- 3. build
if [ "$MODE" = "pixi" ]; then
  eval "$("$HOME/.pixi/bin/pixi" shell-hook --manifest-path "$LAB/pixi.toml")"
else
  source /opt/ros/jazzy/setup.bash
fi
say "building the ROSbot XL packages"
( cd "$DEPS_WS" && colcon build --symlink-install --packages-select $PKGS --cmake-args -DBUILD_TESTING=OFF )
source "$DEPS_WS/install/local_setup.bash"
say "building this project"
( cd "$REPO" && colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF )

say "done. Next:"
echo "  bash tools/lab/smoke_test.sh      # checks one headless run starts and mows"
echo "  bash tools/lab/start_sweep.sh     # starts the full sweep in tmux"
