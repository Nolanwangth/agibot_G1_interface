#!/usr/bin/env bash
# 用法：conda activate agibot-g1 后 source 本文件。

_agibot_project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export A2D_SDK_DIR="${_agibot_project_root}/a2d_sdk"

if [[ ! -f "${A2D_SDK_DIR}/env.sh" || ! -d "${A2D_SDK_DIR}/python/a2d_sdk" ]]; then
    printf 'GDK 未准备好：%s（需要 env.sh 和 python/a2d_sdk）。\n' "$A2D_SDK_DIR" >&2
    unset _agibot_project_root
    return 1
fi

if [[ ! -f /opt/ros/humble/setup.bash || ! -f "${A2D_SDK_DIR}/forwarder/app/share/genie_msgs/local_setup.bash" ]]; then
    printf 'ROS 环境未准备好：需要 ROS 2 Humble 和 GDK forwarder 消息；安装 ROS 后运行 bash scripts/setup_gdk.sh。\n' >&2
    unset _agibot_project_root
    return 1
fi

unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH
# 保持当前环境的 Python 包优先于 ROS 系统包。
_agibot_python_paths="$(python -c 'import sys; print(":".join(p for p in sys.path if p.endswith(("site-packages", "dist-packages"))))')" || return 1

# 加载 ROS 和机器人消息；daemon / forwarder 由官方 robot_service.py 启动。
source /opt/ros/humble/setup.bash
export ROS_VERSION=2
export ROS_PYTHON_VERSION=3
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=1
export ROS_DISTRO=humble
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source "${A2D_SDK_DIR}/forwarder/app/share/genie_msgs/local_setup.bash"

export PYTHONPATH="${_agibot_project_root}:${A2D_SDK_DIR}/python:${_agibot_python_paths}${PYTHONPATH:+:${PYTHONPATH}}"

# 沿用官方 GDK 通讯配置，保留调用方指定的机器人网卡地址。
export LOCATOR_IP="${LOCATOR_IP:-10.42.0.11}"
export AORTA_DISCOVERY_URI="${AORTA_DISCOVERY_URI:-http://10.42.0.101:2379}"
export PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python
export DYLOG_log_dir="${A2D_SDK_DIR}/log"
export DYLOG_LOG_SIZE=20000
export DYLOG_DEFAULT_LEVEL=FATAL
mkdir -p "$DYLOG_log_dir"

unset _agibot_project_root _agibot_python_paths
