#!/usr/bin/env python3
"""在基线构建机下载可离线安装的 NVIDIA Container Toolkit 包。"""

from __future__ import annotations

import argparse
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import tempfile

from offline_nvidia_toolkit import OfflinePackage, PACKAGE_NAMES, render_manifest, sha256


class PrepareError(RuntimeError):
    """无法在构建机准备离线 Toolkit 包。"""


def os_release() -> dict[str, str]:
    values: dict[str, str] = {}
    try:
        lines = Path("/etc/os-release").read_text(encoding="utf-8").splitlines()
    except OSError as error:
        raise PrepareError(f"无法读取 /etc/os-release: {error}") from error
    for line in lines:
        if "=" in line:
            key, value = line.split("=", 1)
            values[key] = value.strip().strip('"')
    return values


def installed_version(package: str) -> str:
    result = subprocess.run(
        ["dpkg-query", "-W", "-f=${db:Status-Abbrev}\\t${Version}\\t${Architecture}", package],
        capture_output=True,
        text=True,
        check=False,
    )
    fields = result.stdout.strip().split("\t")
    if result.returncode != 0 or len(fields) != 3 or not fields[0].startswith("ii ") or fields[2] != "amd64":
        raise PrepareError(f"构建机未安装 amd64 软件包: {package}")
    return fields[1]


def archive_metadata(path: Path) -> tuple[str, str, str]:
    result = subprocess.run(
        ["dpkg-deb", "-f", str(path), "Package", "Version", "Architecture"],
        capture_output=True,
        text=True,
        check=False,
    )
    fields: dict[str, str] = {}
    for line in result.stdout.splitlines():
        name, separator, value = line.partition(":")
        if separator:
            fields[name.strip()] = value.strip()
    if result.returncode != 0:
        raise PrepareError(f"无法读取 Debian 归档元数据: {path}")
    try:
        return fields["Package"], fields["Version"], fields["Architecture"]
    except KeyError as error:
        raise PrepareError(f"Debian 归档元数据不完整: {path}") from error


def prepare(output: Path) -> Path:
    release = os_release()
    if release.get("ID") != "ubuntu" or release.get("VERSION_ID") != "24.04" or platform.machine().lower() not in {"x86_64", "amd64"}:
        raise PrepareError("基线构建机必须是 Ubuntu 24.04 amd64")
    if shutil.which("apt-get") is None or shutil.which("dpkg-deb") is None:
        raise PrepareError("构建机缺少 apt-get 或 dpkg-deb")
    output = output.expanduser().resolve()
    if output.exists():
        raise PrepareError(f"离线 Toolkit 输出目录已存在: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    staging = Path(tempfile.mkdtemp(prefix=f".{output.name}.incomplete-", dir=output.parent))
    try:
        packages: list[OfflinePackage] = []
        for name in PACKAGE_NAMES:
            version = installed_version(name)
            print(f"下载 {name}={version}…", flush=True)
            result = subprocess.run(["apt-get", "download", f"{name}={version}"], cwd=staging, check=False)
            if result.returncode != 0:
                raise PrepareError(f"无法下载 {name}={version}")
            archives = list(staging.glob(f"{name}_*.deb"))
            if len(archives) != 1:
                raise PrepareError(f"下载 {name} 后未获得唯一 .deb 归档")
            archive = archives[0]
            package_name, package_version, architecture = archive_metadata(archive)
            if package_name != name or package_version != version or architecture != "amd64":
                raise PrepareError(f"下载归档与构建机已安装版本不一致: {archive.name}")
            packages.append(OfflinePackage(name=name, version=version, archive=archive, sha256=sha256(archive)))
        (staging / "manifest.ini").write_text(render_manifest(tuple(packages)), encoding="utf-8")
        staging.replace(output)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    print(f"完成: NVIDIA Container Toolkit 离线包已生成: {output}")
    return output


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="不存在的离线 Toolkit 输出目录")
    args = parser.parse_args(argv)
    try:
        prepare(args.output)
        return 0
    except PrepareError as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
