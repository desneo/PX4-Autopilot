#!/usr/bin/env python3
"""在 Ubuntu/Debian 开发机联网安装 Git 与 SSH 基础依赖。"""

from __future__ import annotations

import os
from pathlib import Path
import shutil
import subprocess
import sys


PACKAGES = ("git", "ca-certificates", "openssh-client")


def main() -> int:
    if os.geteuid() != 0:
        print("错误: 请使用 sudo python3 scripts/install_development_host_dependencies.py", file=sys.stderr)
        return 2
    os_release = Path("/etc/os-release")
    if not os_release.is_file() or shutil.which("apt-get") is None:
        print("错误: 当前脚本仅支持使用 apt-get 的 Ubuntu/Debian 主机", file=sys.stderr)
        return 2
    commands = (["apt-get", "update"], ["apt-get", "install", "-y", *PACKAGES])
    for command in commands:
        print("执行:", " ".join(command), flush=True)
        result = subprocess.run(command, check=False)
        if result.returncode != 0:
            print(f"错误: 命令失败，退出码 {result.returncode}: {' '.join(command)}", file=sys.stderr)
            return result.returncode or 2
    print("完成: Git、CA 证书与 OpenSSH 客户端已安装")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
