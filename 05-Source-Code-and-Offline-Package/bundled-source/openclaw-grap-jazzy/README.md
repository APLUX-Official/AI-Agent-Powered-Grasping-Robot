# IQ8 机械臂运控与视觉检测

在 IQ8 上使用 ROS 2 Jazzy 原生构建。安装后在新终端进入工作区，执行：

```bash
source offline/env.bash
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE="$PWD/.venv/bin/python3"
```

完整安装、现场标定和验证步骤见发布目录的使用说明。GenieX、Qwen 和 OpenClaw 由各自的离线包提供。
