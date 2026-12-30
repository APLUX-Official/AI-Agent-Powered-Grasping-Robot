#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
source /etc/os-release
if [[ "$VERSION_CODENAME" != noble || "$(dpkg --print-architecture)" != arm64 ]]; then
  echo "[错误] 此入口需要 Ubuntu 24.04 ARM64。" >&2
  exit 1
fi

# 需预先配置 Ubuntu Noble 的官方 ROS 2 APT 源。
sudo apt-get install -y --no-install-recommends \
  ros-jazzy-ros-base ros-jazzy-cv-bridge ros-jazzy-pinocchio ros-jazzy-message-filters \
  ros-jazzy-moveit-ros-planning ros-jazzy-moveit-planners-ompl ros-jazzy-moveit-kinematics \
  python3-colcon-common-extensions build-essential cmake python3-venv \
  libopencv-dev python3-opencv python3-scipy python3-matplotlib python3-pil

sudo install -m 0644 third_party/aurora930/99-aurora930.rules /etc/udev/rules.d/99-aurora930.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=3251 --attr-match=idProduct=1930

python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install --only-binary=:all: 'numpy<2' 'open3d==0.20.0'
.venv/bin/python -m pip install --no-index --no-deps \
  third_party/panthera/Panthera-HT_SDK/panthera_python/motor_whl/hightorque_robot-1.0.0-cp312-cp312-linux_aarch64.whl

ROS_DISTRO=jazzy bash tools/build_workspace.sh "$@"
