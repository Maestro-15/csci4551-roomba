# sets up a shell for the mower on the lab machine. Use with:  source tools/lab/env.sh
# setup_lab.sh writes tools/lab/.mode ("system" = /opt/ros/jazzy, "pixi" = RoboStack env in this folder)

_LAB="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_REPO="$(cd "$_LAB/../.." && pwd)"
DEPS_WS="${DEPS_WS:-$HOME/mower_deps_ws}"
_MODE="$(cat "$_LAB/.mode" 2>/dev/null || echo unknown)"

if [ "$_MODE" = "pixi" ]; then
  eval "$("$HOME/.pixi/bin/pixi" shell-hook --manifest-path "$_LAB/pixi.toml")"
elif [ "$_MODE" = "system" ]; then
  source /opt/ros/jazzy/setup.bash
else
  echo "env.sh: run tools/lab/setup_lab.sh first" >&2
  return 1 2>/dev/null || exit 1
fi

# Husarion packages built from source
if [ -f "$DEPS_WS/install/local_setup.bash" ]; then
  source "$DEPS_WS/install/local_setup.bash"
  # let Gazebo find model://<pkg>/... meshes in each package's share folder
  _gz=""
  for _d in "$DEPS_WS"/install/*/share; do [ -d "$_d" ] && _gz="$_gz:$_d"; done
  export GZ_SIM_RESOURCE_PATH="${_gz#:}${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
fi

# this project
[ -f "$_REPO/install/local_setup.bash" ] && source "$_REPO/install/local_setup.bash"

# over SSH the GPU (/dev/dri/renderD128) usually only allows whoever is at the console, so Gazebo
# can't render the lidar and cameras. Render on the CPU through a private virtual display instead.
if [ ! -r /dev/dri/renderD128 ] || [ ! -w /dev/dri/renderD128 ]; then
  source "$_LAB/virtual_display.sh"
fi

# keep ROS and Gazebo on this machine, away from other people's runs on the network
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
unset _gz _d
