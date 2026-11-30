#!/bin/bash
# Aeroarx common 仓库：行尾归一化 -> rebase 到远程 -> push
set -u
cd /mnt/d/myProject/Aeroarx/projects/anti-uav/common || exit 1
git config core.fileMode false

for f in $(git status --porcelain | awk '$1=="M"{print $2}'); do
  sed -i 's/\r$//' "$f"
done
git add -u
git reset -q
echo "--- 归一化后状态 ---"
git status --porcelain | head -3

git rebase origin/main 2>&1 | tail -2
echo "--- rebase 后 ---"
git log --oneline -3
git push origin main 2>&1 | tail -2
