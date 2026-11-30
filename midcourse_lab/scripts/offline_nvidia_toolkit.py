#!/usr/bin/env python3
"""NVIDIA Container Toolkit 离线包的清单与校验工具。"""

from __future__ import annotations

import configparser
from dataclasses import dataclass
import hashlib
from pathlib import Path


PACKAGE_NAMES = (
    "libnvidia-container1",
    "libnvidia-container-tools",
    "nvidia-container-toolkit-base",
    "nvidia-container-toolkit",
)
MANIFEST_NAME = "manifest.ini"


class OfflineToolkitError(RuntimeError):
    """离线 Toolkit 包不完整或已损坏。"""


@dataclass(frozen=True)
class OfflinePackage:
    name: str
    version: str
    archive: Path
    sha256: str


@dataclass(frozen=True)
class OfflineToolkitBundle:
    root: Path
    manifest_sha256: str
    packages: tuple[OfflinePackage, ...]


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def render_manifest(packages: tuple[OfflinePackage, ...]) -> str:
    lines = [
        "; 由 prepare_offline_nvidia_toolkit.py 在基线构建机生成。",
        "; 仅适用于 Ubuntu 24.04 amd64；目标机离线安装时会逐项校验 SHA-256。",
        "[format]",
        "name = midcourse_lab_offline_nvidia_container_toolkit",
        "version = 1",
        "",
        "[platform]",
        "os_id = ubuntu",
        "os_version = 24.04",
        "architecture = amd64",
        "",
    ]
    for package in packages:
        lines.extend(
            [
                f"[package.{package.name}]",
                f"version = {package.version}",
                f"archive = {package.archive.name}",
                f"sha256 = {package.sha256}",
                "",
            ]
        )
    return "\n".join(lines)


def validate_offline_toolkit(root: Path) -> OfflineToolkitBundle:
    root = root.expanduser().resolve()
    manifest = root / MANIFEST_NAME
    if not manifest.is_file():
        raise OfflineToolkitError(f"离线 NVIDIA Toolkit 清单不存在: {manifest}")
    parser = configparser.ConfigParser(interpolation=None)
    try:
        parser.read_string(manifest.read_text(encoding="utf-8"))
    except (OSError, configparser.Error) as error:
        raise OfflineToolkitError(f"离线 NVIDIA Toolkit 清单无法读取: {manifest}: {error}") from error
    if parser.get("format", "name", fallback="") != "midcourse_lab_offline_nvidia_container_toolkit":
        raise OfflineToolkitError("离线 NVIDIA Toolkit 清单类型不匹配")
    if parser.get("format", "version", fallback="") != "1":
        raise OfflineToolkitError("离线 NVIDIA Toolkit 清单版本不受支持")
    platform = parser["platform"] if parser.has_section("platform") else {}
    if platform.get("os_id") != "ubuntu" or platform.get("os_version") != "24.04" or platform.get("architecture") != "amd64":
        raise OfflineToolkitError("离线 NVIDIA Toolkit 仅支持 Ubuntu 24.04 amd64")

    packages: list[OfflinePackage] = []
    seen_archives: set[str] = set()
    for name in PACKAGE_NAMES:
        section = f"package.{name}"
        if not parser.has_section(section):
            raise OfflineToolkitError(f"离线 NVIDIA Toolkit 清单缺少 {section}")
        version = parser.get(section, "version", fallback="")
        archive_name = parser.get(section, "archive", fallback="")
        expected = parser.get(section, "sha256", fallback="")
        archive = root / archive_name
        if not version or not archive_name or Path(archive_name).name != archive_name or archive_name in seen_archives:
            raise OfflineToolkitError(f"离线 NVIDIA Toolkit 的 {section} 条目非法")
        if len(expected) != 64 or any(character not in "0123456789abcdef" for character in expected):
            raise OfflineToolkitError(f"离线 NVIDIA Toolkit 的 {section}.sha256 非法")
        if not archive.is_file() or archive.is_symlink():
            raise OfflineToolkitError(f"离线 NVIDIA Toolkit 归档不存在或不是普通文件: {archive}")
        actual = sha256(archive)
        if actual != expected:
            raise OfflineToolkitError(f"离线 NVIDIA Toolkit 归档校验失败: {archive.name}")
        seen_archives.add(archive_name)
        packages.append(OfflinePackage(name=name, version=version, archive=archive, sha256=actual))
    return OfflineToolkitBundle(root=root, manifest_sha256=sha256(manifest), packages=tuple(packages))


def fingerprint(bundle: OfflineToolkitBundle) -> tuple[str, tuple[tuple[str, str, str], ...]]:
    """忽略拷贝后的根目录，比较离线包是否发生变化。"""
    return bundle.manifest_sha256, tuple((item.name, item.version, item.sha256) for item in bundle.packages)
