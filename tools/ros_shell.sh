#!/usr/bin/env bash
set -euo pipefail

PINCHY_WS="${PINCHY_WS:-$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)}"
PINCHY_ROS_IMAGE="${PINCHY_ROS_IMAGE:-pinchy-ros:humble-dev}"

exec rocker \
  --nvidia \
  --x11 \
  --user \
  --name pinchy-ros \
  --network host \
  --ipc host \
  --env \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ROS_DOMAIN_ID=0 \
    QT_QPA_PLATFORM=xcb \
  --volume "$PINCHY_WS:/ws" \
  -- \
  "$PINCHY_ROS_IMAGE" bash
