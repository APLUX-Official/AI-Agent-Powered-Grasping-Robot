#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source "$ROOT/tools/ros_environment.sh"
openclaw_source_ros_environment "$ROOT"

CALIBRATION_FILE="$ROOT/src/openclaw_grasp_calibration/calibration_data/active.yaml"
if [[ ! -f "$CALIBRATION_FILE" ]]; then
  echo "[错误] 缺少标定配置：$CALIBRATION_FILE" >&2
  echo "请先运行 bash tools/start_calibration.sh，并在网页中完成标定。" >&2
  exit 1
fi
exec ros2 launch openclaw_grasp_bringup grasp.launch.py "$@"
