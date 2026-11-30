#!/bin/bash
# 补齐 binutils 运行所需的内部库（我之前误认为是宿主机已有而过滤掉了）
set -u
cd "$HOME/xcomp/debs" || exit 1
for p in binutils-common libbinutils0 libopcodes libbfd libsframe0; do
  if ls "${p}"_*.deb >/dev/null 2>&1; then
    echo "skip $p"
    continue
  fi
  apt-get -o Acquire::http::Proxy=false -o Acquire::https::Proxy=false download "$p" >/tmp/dl_"$p".log 2>&1 \
    && echo "ok   $p" || { echo "FAIL $p"; tail -2 "/tmp/dl_$p.log"; }
done
for d in binutils-common_*.deb libbinutils0_*.deb libopcodes_*.deb libbfd_*.deb libsframe0_*.deb; do
  [ -f "$d" ] && dpkg -x "$d" "$HOME/xcomp/root"
done
# 重新冒烟测试
export PATH="$HOME/xcomp/bin:$PATH"
aarch64-linux-gnu-g++ /tmp/hello_a64.c -o /tmp/hello_a64 && file /tmp/hello_a64
