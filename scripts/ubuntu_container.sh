#!/usr/bin/env bash

set -euo pipefail

MACHINE="ubuntu-jazzy"
ROOTFS="/var/lib/machines/$MACHINE"

if [[ -z "${DISPLAY:-}" ]]; then
    echo "DISPLAY empty. Check XWayland on Sway"
    exit 1
fi

ARGS=(
    --boot
    --directory="$ROOTFS"
    --machine="$MACHINE"

    --bind-ro=/tmp/.X11-unix

    --setenv="DISPLAY=$DISPLAY"
    --setenv="QT_QPA_PLATFORM=xcb"

    --setenv="ROS_DOMAIN_ID=30"
    --setenv="ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET"
)

if [[ -d /dev/dri ]]; then
    ARGS+=(
        --bind=/dev/dri
        --property="DeviceAllow=char-drm rw"
    )
fi

AUTH="${XAUTHORITY:-$HOME/.Xauthority}"

if [[ -f "$AUTH" ]]; then
    ARGS+=(
        --bind-ro="$AUTH:/run/molly-xauthority"
        --setenv="XAUTHORITY=/run/molly-xauthority"
    )
fi

sudo systemd-nspawn "${ARGS[@]}"
