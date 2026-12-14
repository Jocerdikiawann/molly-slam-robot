#!/usr/bin/env bash

set -e

source /opt/ros/jazzy/setup.bash

WORKSPACE="$HOME/workspace/molly-slam-robot"
CAMERA_HOME="$HOME/workspace/molly-camera/install"

if [[ -f "$WORKSPACE/install/setup.bash" ]]; then
    source "$WORKSPACE/install/setup.bash"
fi

export PATH="$CAMERA_HOME/bin:$PATH"

export LD_LIBRARY_PATH="$CAMERA_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

exec ros2 run camera_ros camera_node --ros-args \
    -p width:=640 \
    -p height:=480 \
    -p format:=XRGB8888 \
    -p frame_id:=camera_optical_frame
