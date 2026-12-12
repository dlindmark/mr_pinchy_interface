#!/usr/bin/env bash
set -euo pipefail

PINCHY_WS="${PINCHY_WS:-$HOME/Projects/colcon_workspaces/smarc_ws}"
PINCHY_ROS_IMAGE="${PINCHY_ROS_IMAGE:-osrf/ros:humble-desktop}"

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
