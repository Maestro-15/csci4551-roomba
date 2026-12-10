#!/bin/bash
# Opens a shell in the container, with Gazebo and RViz windows shown in a browser at
#   http://localhost:6080/vnc.html?autoconnect=true&resize=scale
# Works on macOS, Windows and Linux; no GPU needed. Run it again for a second shell.
cd "$(dirname "$0")"
SETUP='source /opt/ros/jazzy/setup.bash; [ -f install/setup.bash ] && source install/setup.bash; exec bash'
if docker ps --format '{{.Names}}' | grep -qx roomba_vnc; then
  exec docker exec -it roomba_vnc bash -c "$SETUP"
fi
docker image inspect csci4551-roomba:jazzy >/dev/null 2>&1 || docker build -t csci4551-roomba:jazzy .
echo "Open http://localhost:6080/vnc.html?autoconnect=true&resize=scale"
# build/, install/ and log/ live in Docker volumes so they don't clash with a build on the host.
exec docker run -it --rm --name roomba_vnc -p 6080:6080 --shm-size=1g \
  -e DISPLAY=:1 -e GZ_IP=127.0.0.1 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v "$PWD":/ws -v roomba_build:/ws/build -v roomba_install:/ws/install -v roomba_log:/ws/log \
  -w /ws csci4551-roomba:jazzy bash -c "start-desktop; $SETUP"
