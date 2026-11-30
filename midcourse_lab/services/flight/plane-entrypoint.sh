#!/usr/bin/env bash
set -euo pipefail

: "${MIDCOURSE_PLANE_ID:=uav1}"
: "${MIDCOURSE_MAVLINK_URL:?MIDCOURSE_MAVLINK_URL 未设置}"

cd /opt/plane
mkdir -p logs
# 外部算法产物由受校验的安装器写入宿主机 runtime/algorithm/。目录优先于
# plane 自身的 $ORIGIN/lib，缺失时保留镜像内的基线算法库作为可靠回退。
if [ -f /opt/plane/algorithm-overlay/libmidcourse_alg.so ]; then
  export LD_LIBRARY_PATH="/opt/plane/algorithm-overlay${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
fi
# 除了 spdlog 的 plane.log，还保留程序 stdout/stderr 的完整副本。算法库的
# [midcourse] 诊断写入 stderr，控制台通过这个文件展示机载进程的完整输出。
exec > >(tee -a logs/plane.console.log) 2>&1
exec ./plane
