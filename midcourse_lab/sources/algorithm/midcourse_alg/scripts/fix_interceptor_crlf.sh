#!/bin/bash
# 把仓库中被污染的 CRLF 统一回 LF（跳过 .git 与构建目录），并刷新索引
set -u
cd /mnt/d/myProject/lanjiedan/interceptor_sim || exit 1
find . -path ./.git -prune -o -path ./outputs -prune -o -path "./.*" -prune -o -type f \
  \( -name "*.py" -o -name "*.md" -o -name "*.yaml" -o -name "*.txt" -o -name ".gitignore" \) \
  -print0 | xargs -0 sed -i 's/\r$//'
git add -u
git reset -q
git status --porcelain
git diff --check && echo CLEAN
