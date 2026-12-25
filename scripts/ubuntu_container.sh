#!/usr/bin/env bash

set -euo pipefail

MACHINE="ubuntu-jazzy"
ROOTFS="/var/lib/machines/$MACHINE"
ROS_DOMAIN_ID_VAL="${ROS_DOMAIN_ID:-30}"

if [[ -z "${DISPLAY:-}" ]]; then
    echo "DISPLAY empty. Check XWayland on Sway"
    exit 1
fi

AUTH="${XAUTHORITY:-$HOME/.Xauthority}"

sudo tee "$ROOTFS/etc/profile.d/ros2-host.sh" >/dev/null <<EOF
export DISPLAY="$DISPLAY"
export QT_QPA_PLATFORM="xcb"
export ROS_DOMAIN_ID="$ROS_DOMAIN_ID_VAL"
export ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET"
export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
EOF

if [[ -f "$AUTH" ]]; then
    echo 'export XAUTHORITY="/run/molly-xauthority"' | sudo tee -a "$ROOTFS/etc/profile.d/ros2-host.sh" >/dev/null
fi

ARGS=(
    --boot
    --directory="$ROOTFS"
    --machine="$MACHINE"

    --bind-ro=/tmp/.X11-unix

    --setenv="DISPLAY=$DISPLAY"
    --setenv="QT_QPA_PLATFORM=xcb"
    --setenv="ROS_DOMAIN_ID=$ROS_DOMAIN_ID_VAL"
    --setenv="ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET"
    --setenv="RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
)

if [[ -d /dev/dri ]]; then
    ARGS+=(
        --bind=/dev/dri
        --property="DeviceAllow=char-drm rw"
    )
fi

if [[ -f "$AUTH" ]]; then
    ARGS+=(
        --bind-ro="$AUTH:/run/molly-xauthority"
        --setenv="XAUTHORITY=/run/molly-xauthority"
    )
fi

exec sudo systemd-nspawn "${ARGS[@]}"
