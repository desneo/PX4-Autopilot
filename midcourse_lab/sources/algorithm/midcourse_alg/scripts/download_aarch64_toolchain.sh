#!/bin/bash
# 免 root 下载 aarch64 交叉编译工具链的全部 deb 包（清华源，绕过失效代理）
set -u
cd "$HOME/xcomp/debs" || exit 1

PKGS="
cpp-11-aarch64-linux-gnu
gcc-11-aarch64-linux-gnu
gcc-11-aarch64-linux-gnu-base
gcc-11-cross-base
gcc-12-cross-base
libasan6-arm64-cross
libatomic1-arm64-cross
libc6-arm64-cross
libc6-dev-arm64-cross
libgcc-11-dev-arm64-cross
libgcc-s1-arm64-cross
libgomp1-arm64-cross
libhwasan0-arm64-cross
libitm1-arm64-cross
liblsan0-arm64-cross
libstdc++-11-dev-arm64-cross
libstdc++6-arm64-cross
libtsan0-arm64-cross
libubsan1-arm64-cross
linux-libc-dev-arm64-cross
"

for p in $PKGS; do
  if ls "${p}"_*.deb >/dev/null 2>&1; then
    echo "skip $p (already downloaded)"
    continue
  fi
  apt-get -o Acquire::http::Proxy=false -o Acquire::https::Proxy=false download "$p" >/tmp/dl_"$p".log 2>&1 \
    && echo "ok   $p" || { echo "FAIL $p"; tail -2 "/tmp/dl_$p.log"; }
done
echo "---"
ls -la ./*.deb | wc -l
