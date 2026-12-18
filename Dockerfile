# ROS 2 Jazzy + Gazebo Harmonic on Ubuntu 24.04, for running this project on a
# machine that is not Ubuntu 24.04. Builds on Intel and Apple Silicon. See README.md.
#
#   docker build -t csci4551-roomba:jazzy .
#   ./enter_vnc.sh      any OS, windows shown in a browser
#   ./enter.sh          Linux with an X11 display and NVIDIA GPU
FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-desktop \
      ros-jazzy-ros-gz \
      ros-jazzy-rosbot-gazebo \
      ros-jazzy-slam-toolbox \
      ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
      ros-jazzy-robot-localization \
      ros-jazzy-pointcloud-to-laserscan \
      ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-xacro \
      ros-jazzy-rqt-image-view \
      python3-colcon-common-extensions python3-numpy \
      xvfb x11vnc novnc python3-websockify fluxbox xterm \
    && rm -rf /var/lib/apt/lists/*

COPY docker/start-desktop /usr/local/bin/start-desktop

RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc && \
    echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc
WORKDIR /ws
