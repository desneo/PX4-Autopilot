#!/usr/bin/env bash
# 查看三仓库状态
set -e
for repo in midcourse_alg interceptor_sim; do
  echo "===== $repo ====="
  git -C /mnt/d/myProject/lanjiedan/$repo status --short --branch
done
echo "===== Aeroarx common ====="
git -C /mnt/d/myProject/Aeroarx/projects/anti-uav/common status --short --branch
