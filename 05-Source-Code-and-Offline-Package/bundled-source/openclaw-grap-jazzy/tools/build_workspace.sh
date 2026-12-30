#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

source "$ROOT/.venv/bin/activate"
source "$ROOT/tools/ros_environment.sh"
set +u
openclaw_source_ros_underlay
set -u

colcon build --symlink-install --cmake-args \
  -DPython3_EXECUTABLE="$ROOT/.venv/bin/python3" \
  "$@"

echo "构建完成。运行入口会自行加载环境，无需修改 install/ 下的文件。"
