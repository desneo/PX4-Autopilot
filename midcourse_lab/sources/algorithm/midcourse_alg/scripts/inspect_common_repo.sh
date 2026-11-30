#!/bin/bash
cd /mnt/d/myProject/Aeroarx/projects/anti-uav/common || exit 1
echo "--- status ---"
git status
echo "--- branches containing 63674d6 ---"
git branch -a --contains 63674d6 2>&1
echo "--- reflog ---"
git reflog | head -8
