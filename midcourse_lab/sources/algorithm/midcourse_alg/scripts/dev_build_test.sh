#!/usr/bin/env bash
# 构建 + 单元测试 + pybind 测试
set -e
cd /mnt/d/myProject/lanjiedan/midcourse_alg
cmake -S . -B build > /tmp/build_cfg.log 2>&1
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
