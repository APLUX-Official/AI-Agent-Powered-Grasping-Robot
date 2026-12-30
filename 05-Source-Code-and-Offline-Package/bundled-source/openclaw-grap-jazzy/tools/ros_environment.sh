#!/usr/bin/env bash
# 本文件由其他 Bash 脚本 source，不单独执行。

openclaw_source_ros_underlay() {
  local distro="${ROS_DISTRO:-jazzy}"
  local setup="/opt/ros/$distro/setup.bash"
  if [[ ! -f "$setup" ]]; then
    echo "[错误] ROS 2 $distro 未找到：$setup" >&2
    return 1
  fi
  source "$setup"
}

# ROS 2 生成的环境脚本允许读取尚未定义的变量。
openclaw_source_ros_environment() {
  local workspace_root="$1"
  local restore_nounset=0

  case "$-" in
    *u*)
      restore_nounset=1
      set +u
      ;;
  esac

  # 激活项目虚拟环境，供直接运行 python 和构建工具使用。
  if [[ -f "$workspace_root/.venv/bin/activate" ]]; then
    export PYTHONNOUSERSITE=1
    source "$workspace_root/.venv/bin/activate"
  fi

  if ! openclaw_source_ros_underlay; then
    if (( restore_nounset )); then set -u; fi
    return 1
  fi

  if [[ ! -f "$workspace_root/install/setup.bash" ]]; then
    echo "[错误] 项目尚未构建。请先执行：colcon build --symlink-install" >&2
    if (( restore_nounset )); then set -u; fi
    return 1
  fi
  if ! source "$workspace_root/install/setup.bash"; then
    echo "[错误] 工作空间环境加载失败，请重新构建项目" >&2
    if (( restore_nounset )); then set -u; fi
    return 1
  fi

  # colcon 生成的 console_scripts 使用系统解释器。
  if [[ -x "$workspace_root/.venv/bin/python3" ]]; then
    local venv_site
    venv_site="$("$workspace_root/.venv/bin/python3" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
    local cmeel_site="$venv_site/cmeel.prefix/lib/$(basename "$(dirname "$venv_site")")/site-packages"
    export PYTHONPATH="$venv_site:$cmeel_site${PYTHONPATH:+:$PYTHONPATH}"
  fi

  if (( restore_nounset )); then set -u; fi
}
