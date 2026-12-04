#!/usr/bin/env bash
set -eo pipefail

ROS_SETUP="${ROS_SETUP:-/opt/ros/foxy/setup.bash}"
UNITREE_SETUP="${UNITREE_SETUP:-}"
CAMERA_DEVICE="${CAMERA_DEVICE:-0}"
CAMERA_WIDTH="${CAMERA_WIDTH:-640}"
CAMERA_HEIGHT="${CAMERA_HEIGHT:-480}"
CAMERA_FREQUENCY="${CAMERA_FREQUENCY:-15.0}"
CAMERA_FRAME_ID="${CAMERA_FRAME_ID:-camera_link}"

if [[ ! -f "$ROS_SETUP" ]]; then
    printf 'ROS setup file not found: %s\n' "$ROS_SETUP" >&2
    exit 1
fi

if [[ ! -e "/dev/video${CAMERA_DEVICE}" ]]; then
    printf 'Camera device not found: /dev/video%s\n' "$CAMERA_DEVICE" >&2
    exit 1
fi

# shellcheck disable=SC1090
source "$ROS_SETUP"

if [[ -n "$UNITREE_SETUP" ]]; then
    if [[ ! -f "$UNITREE_SETUP" ]]; then
        printf 'Unitree overlay setup file not found: %s\n' "$UNITREE_SETUP" >&2
        printf 'Search the robot with: find /home/unitree -path "*/install/*setup.bash" -print\n' >&2
        exit 1
    fi

    # shellcheck disable=SC1090
    source "$UNITREE_SETUP"
fi
ros2 pkg prefix unitree_api
ros2 pkg prefix unitree_go
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

exec ros2 run image_tools cam2image --ros-args \
    -r image:=/camera/image_raw \
    -p device_id:="$CAMERA_DEVICE" \
    -p width:="$CAMERA_WIDTH" \
    -p height:="$CAMERA_HEIGHT" \
    -p frequency:="$CAMERA_FREQUENCY" \
    -p frame_id:="$CAMERA_FRAME_ID"
