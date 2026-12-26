#!/usr/bin/env bash

ENV="$1"

if [ "$ENV" = "de" ]; then
  TARGET="molly.local"
elif [ "$ENV" = "pi" ]; then
  TARGET="todoroki-1406.local"
else
  echo "Use: source $0 <de|pi> (de = desktop, pi = raspi)"
  return 1 2>/dev/null || exit 1
fi

PEER_IP="$(avahi-resolve -4 -n "$TARGET" | awk '{print $2}')"
if [ -z "$PEER_IP" ]; then
  echo "Gagal resolve $TARGET"
  return 1 2>/dev/null || exit 1
fi

export ROS_STATIC_PEERS="$PEER_IP"
echo "ROS_STATIC_PEERS=$ROS_STATIC_PEERS"
ros2 daemon stop && ros2 daemon start
