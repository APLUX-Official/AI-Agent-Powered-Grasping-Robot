#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source "$ROOT/tools/ros_environment.sh"
openclaw_source_ros_environment "$ROOT"

exec ros2 launch openclaw_grasp_bringup calibration.launch.py "$@"
