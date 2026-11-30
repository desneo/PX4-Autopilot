#!/bin/bash
cd /mnt/d/myProject/lanjiedan/interceptor_sim || exit 1
echo "--- 行尾检查（有 CRLF 的文件数）---"
n=0
for f in $(git status --porcelain | awk '$1=="M"{print $2}'); do
  if file "$f" | grep -q CRLF; then n=$((n+1)); fi
done
echo "CRLF 文件数: $n / $(git status --porcelain | awk '$1=="M"' | wc -l)"
echo "--- 内容 diff 统计（忽略行尾）---"
git -c core.whitespace=cr-at-eol diff --numstat | awk '{a+=$1; d+=$2} END {print "新增:", a, "删除:", d}'
echo "--- 纯行尾噪音验证：归一化后是否还有差异 ---"
git diff --ignore-cr-at-eol --stat | cat | tail -3
