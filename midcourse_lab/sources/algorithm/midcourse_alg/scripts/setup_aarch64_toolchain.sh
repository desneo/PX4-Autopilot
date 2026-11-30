#!/bin/bash
# 生成可重定位的 aarch64 交叉编译包装脚本
# - gcc/g++/cpp：加 -B 与 --sysroot 重定位参数
# - binutils 工具（ar/ranlib/strip 等）：只补 LD_LIBRARY_PATH，不透传 gcc 参数
set -u
ROOT="$HOME/xcomp/root"
BINDIR="$HOME/xcomp/bin"
rm -rf "$BINDIR"
mkdir -p "$BINDIR"

gen_cc() {
  local name="$1" real="$2"
  printf '%s\n' \
    '#!/bin/bash' \
    'ROOT="$HOME/xcomp/root"' \
    'export LD_LIBRARY_PATH="$ROOT/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"' \
    "exec \"\$ROOT/usr/bin/$real\" -B\"\$ROOT/usr/lib/gcc-cross/aarch64-linux-gnu/11/\" -B\"\$ROOT/usr/aarch64-linux-gnu/lib\" --sysroot=\"\$ROOT\" \"\$@\"" \
    > "$BINDIR/$name"
  chmod +x "$BINDIR/$name"
}

gen_bin() {
  local name="$1" real="$2"
  printf '%s\n' \
    '#!/bin/bash' \
    'ROOT="$HOME/xcomp/root"' \
    'export LD_LIBRARY_PATH="$ROOT/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"' \
    "exec \"\$ROOT/usr/bin/$real\" \"\$@\"" \
    > "$BINDIR/$name"
  chmod +x "$BINDIR/$name"
}

for t in addr2line ar as c++filt dwp elfedit gprof ld ld.bfd nm objcopy objdump ranlib readelf size strings strip; do
  [ -f "$ROOT/usr/bin/aarch64-linux-gnu-$t" ] && gen_bin "aarch64-linux-gnu-$t" "aarch64-linux-gnu-$t"
done
for t in cpp-11 g++-11 gcc-11 gcc-ar-11 gcc-nm-11 gcc-ranlib-11 gcov-11 gcov-dump-11; do
  [ -f "$ROOT/usr/bin/aarch64-linux-gnu-$t" ] && gen_cc "aarch64-linux-gnu-$t" "aarch64-linux-gnu-$t"
done
# 无版本号后缀的常用名（cmake 按 triple 查找时用这些名字）
gen_cc aarch64-linux-gnu-gcc aarch64-linux-gnu-gcc-11
gen_cc aarch64-linux-gnu-g++ aarch64-linux-gnu-g++-11
gen_cc aarch64-linux-gnu-cpp aarch64-linux-gnu-cpp-11
gen_bin aarch64-linux-gnu-ar aarch64-linux-gnu-ar
gen_bin aarch64-linux-gnu-ranlib aarch64-linux-gnu-ranlib
gen_bin aarch64-linux-gnu-strip aarch64-linux-gnu-strip
gen_bin aarch64-linux-gnu-nm aarch64-linux-gnu-nm
ls "$BINDIR" | wc -l

export PATH="$BINDIR:$PATH"
aarch64-linux-gnu-g++ /tmp/hello_a64.c -o /tmp/hello_a64 && file /tmp/hello_a64 | cut -d: -f2
