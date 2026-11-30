#!/usr/bin/env python3
"""在目标开发机离线安装 NVIDIA Container Toolkit 并配置 Docker。"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

from offline_nvidia_toolkit import OfflineToolkitError, validate_offline_toolkit


ROOT = Path(__file__).resolve().parents[1]


class InstallError(RuntimeError):
    """目标机不满足离线安装前提。"""


def run(command: list[str]) -> None:
    print("执行:", " ".join(command), flush=True)
    result = subprocess.run(command, check=False)
    if result.returncode != 0:
        raise InstallError(f"命令失败，退出码 {result.returncode}: {' '.join(command)}")


def nvidia_smi() -> str | None:
    """sudo 的 secure_path 往往不含 WSL 的 NVIDIA 工具目录。"""
    from_path = shutil.which("nvidia-smi")
    if from_path is not None:
        return from_path
    wsl_binary = Path("/usr/lib/wsl/lib/nvidia-smi")
    if wsl_binary.is_file() and wsl_binary.stat().st_mode & 0o111:
        return str(wsl_binary)
    return None


def ensure_platform() -> None:
    if os.geteuid() != 0:
        raise InstallError("必须使用 sudo 执行此脚本")
    release: dict[str, str] = {}
    for line in Path("/etc/os-release").read_text(encoding="utf-8").splitlines():
        if "=" in line:
            key, value = line.split("=", 1)
            release[key] = value.strip().strip('"')
    if release.get("ID") != "ubuntu" or release.get("VERSION_ID") != "24.04":
        raise InstallError("离线 Toolkit 仅支持 Ubuntu 24.04")
    nvidia_smi_path = nvidia_smi()
    if nvidia_smi_path is None:
        raise InstallError("未发现 nvidia-smi；请先由系统管理员安装可用的 NVIDIA 驱动")
    run([nvidia_smi_path, "-L"])
    if shutil.which("docker") is None:
        raise InstallError("未发现 Docker Engine；该主机前提未满足")
    for package in ("libc6", "libcap2", "libseccomp2"):
        result = subprocess.run(["dpkg-query", "-W", "-f=${db:Status-Abbrev}", package], capture_output=True, text=True, check=False)
        if result.returncode != 0 or not result.stdout.startswith("ii "):
            raise InstallError(f"目标机缺少 Ubuntu 基础依赖: {package}")


def install(bundle_root: Path) -> None:
    ensure_platform()
    description = validate_offline_toolkit(bundle_root / "host-deps" / "nvidia-container-toolkit")
    run(["dpkg", "--install", *(str(package.archive) for package in description.packages)])
    nvidia_ctk = shutil.which("nvidia-ctk")
    if nvidia_ctk is None:
        raise InstallError("离线 NVIDIA Container Toolkit 安装后未找到 nvidia-ctk")
    run([nvidia_ctk, "runtime", "configure", "--runtime=docker"])
    run(["systemctl", "restart", "docker"])
    result = subprocess.run(["docker", "info", "--format", "{{json .Runtimes}}"], capture_output=True, text=True, check=False)
    if result.returncode != 0 or '"nvidia"' not in result.stdout:
        raise InstallError("Docker 重启后未注册 NVIDIA Container Runtime")
    print("完成: 已离线安装 NVIDIA Container Toolkit 并配置 Docker GPU runtime")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bundle-root", type=Path, default=ROOT.parent, help="开发基线根目录；默认是当前 midcourse_lab 的父目录")
    args = parser.parse_args(argv)
    try:
        install(args.bundle_root.expanduser().resolve())
        return 0
    except (InstallError, OfflineToolkitError, OSError) as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
