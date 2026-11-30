#!/bin/bash
set -u
cd /mnt/d/myProject/Aeroarx/projects/anti-uav/common || exit 1
git config core.fileMode false

if [ -d .git/rebase-merge ] || [ -d .git/rebase-apply ]; then
  git rebase --abort || true
fi
git checkout main 2>&1 | tail -1
git status --porcelain | head -3

# 远程只改了 message.h，我们的提交没碰它，合并应无冲突
git merge origin/main 2>&1 | tail -3
echo "--- 合并后 ---"
git log --oneline -3
git status --porcelain | head -5

git push origin main 2>&1 | tail -2
