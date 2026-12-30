#!/usr/bin/env python3
"""无需手工 source 环境的 OpenClaw 抓取请求入口。"""

import os
from pathlib import Path
import sys


def _ensure_ros_environment():
    try:
        import rclpy  # noqa: F401
        import openclaw_grasp_bringup  # noqa: F401
        return
    except ModuleNotFoundError:
        pass

    root = Path(__file__).resolve().parents[1]
    # 参数通过 Bash 的位置参数传递，避免目标名称被解释为 shell 命令。
    command = (
        'source "$1/tools/ros_environment.sh" && '
        'openclaw_source_ros_environment "$1" && exec python3 "$2" "${@:3}"'
    )
    os.execv(
        "/bin/bash",
        [
            "bash",
            "-c",
            command,
            "openclaw-request-grasp",
            str(root),
            str(Path(__file__).resolve()),
            *sys.argv[1:],
        ],
    )


_ensure_ros_environment()

from openclaw_grasp_bringup.request_grasp import main  # noqa: E402


if __name__ == "__main__":
    main()
