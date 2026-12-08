#!/bin/bash
# Source ROS and the workspace, then run the command.
set -e
# compose runs the container as the host user, who may have no home in the image;
# ROS writes its logs under $HOME/.ros
if [ ! -w "${HOME:-/nonexistent}" ]; then
    export HOME=/tmp/home
    mkdir -p "$HOME"
fi
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /ws/install/setup.bash
exec "$@"
