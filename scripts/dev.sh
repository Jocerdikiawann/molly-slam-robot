#!/usr/bin/env bash

set -e

SESSION="molly"
WORKSPACE="$HOME/workspace/molly-slam-robot"

SETUP="source /opt/ros/jazzy/setup.bash && source install/setup.bash"

if ! tmux has-session -t "=$SESSION" 2>/dev/null; then

    tmux new-session -d \
        -s "$SESSION" \
        -n hardware \
        -c "$WORKSPACE"

    tmux send-keys -t "$SESSION:hardware" \
        "$SETUP && ros2 run robot_hardware esp32_bridge_node --ros-args --params-file robot_hardware/config/robot.yaml" Enter

    tmux new-window -t "$SESSION:" \
        -n lidar \
        -c "$WORKSPACE"

    tmux send-keys -t "$SESSION:lidar" \
        "$SETUP && ros2 launch rplidar_ros rplidar_a1_launch.py serial_port:=/dev/ttyUSB0 frame_id:=laser_frame" Enter

    tmux new-window -t "$SESSION:" \
        -n description \
        -c "$WORKSPACE"

    tmux send-keys -t "$SESSION:description" \
        "$SETUP && ros2 launch robot_description description.launch.py" Enter

    tmux new-window -t "$SESSION:" \
        -n debug \
        -c "$WORKSPACE"

    tmux send-keys -t "$SESSION:debug" \
        "$SETUP" Enter

    tmux select-window -t "$SESSION:debug"
fi

if [[ -n "${TMUX:-}" ]]; then
    tmux switch-client -t "$SESSION"
else
    tmux attach-session -t "$SESSION"
fi
