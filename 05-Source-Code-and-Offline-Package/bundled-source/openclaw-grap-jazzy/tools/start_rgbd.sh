#!/usr/bin/env bash
# Start native ROS 2 Jazzy RGB-D acquisition and CaptureRgbd service.
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
export ROS_DISTRO=jazzy
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-74}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source "$root/tools/ros_environment.sh"
openclaw_source_ros_environment "$root"

exec ros2 launch openclaw_grasp_bringup camera.launch.py "$@"
