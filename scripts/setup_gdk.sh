#!/usr/bin/env bash
# 用法：激活 agibot-g1 后 bash scripts/setup_gdk.sh。
set -e

agibot_project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
agibot_sdk_dir="${agibot_project_root}/a2d_sdk"
agibot_scripts_dir="${agibot_project_root}/scripts"
python -c 'import sys; assert sys.version_info[:2] == (3, 10), "GDK requires Python 3.10"'

if [[ ! -f "${agibot_sdk_dir}/env.sh" ]]; then
    agibot_archive="$(mktemp /tmp/agibot-gdk.XXXXXX.tar.gz)"
    trap 'rm -- "$agibot_archive"' EXIT
    curl -fSL http://10.42.0.101:8849/gdk_server_installer.tar.gz -o "$agibot_archive"
    tar -xzf "$agibot_archive" -C "$agibot_project_root"
fi

# 全部装在项目内；NumPy / SciPy 使用 agibot-g1 中的现有版本。
# --no-deps 不会带入 rosidl_runtime_py 发现消息类型所需的 PyYAML，需显式安装。
python -m pip install --upgrade --no-deps \
    --target "${agibot_sdk_dir}/python" \
    --build-constraint "${agibot_scripts_dir}/gdk-build-constraints.txt" \
    "${agibot_sdk_dir}"/a2d_sdk-*.whl \
    "${agibot_sdk_dir}"/genie_msgs_pb-*.whl \
    "${agibot_sdk_dir}"/cosine_bus-*-cp310-cp310-linux_x86_64.whl \
    'PyYAML>=6,<7' \
    -r "${agibot_scripts_dir}/requirements-gdk.txt"
mkdir -p "${agibot_sdk_dir}/python/a2d_sdk/log"

# 官方默认模式切换流程需要 ROS forwarder。
if [[ ! -x "${agibot_sdk_dir}/forwarder/app/bin/forwarder" ]]; then
    mkdir -p "${agibot_sdk_dir}/forwarder"
    tar -xzf "${agibot_sdk_dir}/forwarder_x86_v1.8.0.tar.gz" -C "${agibot_sdk_dir}/forwarder"
fi
printf 'GDK 已准备好：%s\n' "$agibot_sdk_dir"
