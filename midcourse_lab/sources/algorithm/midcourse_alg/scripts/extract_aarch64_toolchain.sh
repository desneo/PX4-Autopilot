#!/bin/bash
# 把已下载的 deb 全部解包到 ~/xcomp/root
set -u
mkdir -p "$HOME/xcomp/root"
cd "$HOME/xcomp/debs" || exit 1
for d in ./*.deb; do
  dpkg -x "$d" "$HOME/xcomp/root" || echo "FAIL $d"
done
echo "=== bin ==="
ls "$HOME/xcomp/root/usr/bin/" | grep aarch64 | head
echo "=== gcc-cross ==="
ls "$HOME/xcomp/root/usr/lib/gcc-cross/aarch64-linux-gnu/"
echo "=== sysroot ==="
ls "$HOME/xcomp/root/usr/aarch64-linux-gnu/" | head
