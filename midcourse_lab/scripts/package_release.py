#!/usr/bin/env python3
"""把已经构建的 OCI 镜像整理为目标服务器可直接解压的最小发布目录。"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
RELEASE_FILES = (
    "README.md",
    "install.sh",
    "config/lab.example.toml",
    "config/images.ini",
    "compose/compose.yaml",
    "compose/compose.wsl.yaml",
    "scripts/labctl.py",
    "scripts/algorithm_artifact.py",
    "scripts/install_algorithm_artifact.py",
    "scripts/runtime_regression.py",
    "runtime/.gitkeep",
    "docs/ARCHITECTURE.md",
    "docs/TARGET_DEPLOYMENT.md",
)


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def copy_file(source: Path, destination: Path) -> None:
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, destination)


def safe_image_archive(root: Path, value: object) -> tuple[Path, Path]:
    """解析运行清单中的 images/ 相对路径，避免打包时复制未声明的文件。"""
    if not isinstance(value, str):
        raise RuntimeError("镜像清单 archive 非法")
    relative = Path(value)
    if relative.is_absolute() or ".." in relative.parts or not relative.parts or relative.parts[0] != "images":
        raise RuntimeError(f"镜像清单 archive 必须位于 images/: {value}")
    source = root / relative
    try:
        source.resolve().relative_to((root / "images").resolve())
    except ValueError as error:
        raise RuntimeError(f"镜像清单 archive 逃出了 images/: {value}") from error
    return source, Path(*relative.parts[1:])


def validate_manifest() -> dict:
    manifest_path = ROOT / "images" / "manifest.json"
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (FileNotFoundError, json.JSONDecodeError) as error:
        raise RuntimeError("未找到有效 images/manifest.json；请先执行 build_release.py") from error
    images = manifest.get("images")
    if not isinstance(images, list) or not images:
        raise RuntimeError("镜像清单没有 images 条目")
    for item in images:
        if not isinstance(item, dict):
            raise RuntimeError("镜像清单条目非法")
        archive, _ = safe_image_archive(ROOT, item.get("archive"))
        digest = item.get("sha256")
        if not archive.is_file() or not isinstance(digest, str) or sha256(archive) != digest:
            raise RuntimeError(f"镜像归档校验失败: {archive}")
    return manifest


def copy_runtime_images(manifest: dict, output: Path) -> None:
    """纯运行发布包只携带运行清单声明的六份 OCI 归档，不携带开发缓存。"""
    images_output = output / "images"
    images_output.mkdir(parents=True, exist_ok=True)
    copy_file(ROOT / "images" / "manifest.json", images_output / "manifest.json")
    for item in manifest["images"]:
        source, relative = safe_image_archive(ROOT, item["archive"])
        copy_file(source, images_output / relative)


def create_deb_repository(debs: Path) -> None:
    """为离线安装器生成只包含本地 DEB 的 APT Packages 索引。"""
    scanner = shutil.which("dpkg-scanpackages")
    if scanner is None:
        raise RuntimeError("构建机缺少 dpkg-scanpackages；无法生成离线 Docker 仓库索引")
    packages = debs / "Packages"
    with packages.open("w", encoding="utf-8") as stream:
        result = subprocess.run(
            [scanner, ".", "/dev/null"],
            cwd=debs,
            stdout=stream,
            stderr=subprocess.PIPE,
            text=True,
            check=False,
        )
    if result.returncode != 0 or packages.stat().st_size == 0:
        packages.unlink(missing_ok=True)
        detail = result.stderr.strip()
        raise RuntimeError(f"无法生成离线 Docker 仓库索引{': ' + detail if detail else ''}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="发布目录；默认 dist/midcourse-lab-<version>")
    parser.add_argument("--debs", type=Path, help="可选的离线 Docker DEB 目录")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    manifest = validate_manifest()
    version = str(manifest.get("version", "release"))
    output = (args.output or ROOT / "dist" / f"midcourse-lab-{version}").resolve()
    if output.exists():
        raise RuntimeError(f"拒绝覆盖已有发布目录: {output}")
    output.mkdir(parents=True)
    for relative in RELEASE_FILES:
        source = ROOT / relative
        if not source.is_file():
            raise RuntimeError(f"发布文件缺失: {source}")
        copy_file(source, output / relative)
    copy_runtime_images(manifest, output)
    if args.debs is not None:
        debs = args.debs.resolve()
        if not debs.is_dir():
            raise RuntimeError(f"离线 Docker DEB 目录不存在: {debs}")
        shutil.copytree(debs, output / "debs")
        create_deb_repository(output / "debs")
    (output / "install.sh").chmod(0o755)
    (output / "scripts" / "labctl.py").chmod(0o755)
    (output / "scripts" / "install_algorithm_artifact.py").chmod(0o755)
    (output / "scripts" / "runtime_regression.py").chmod(0o755)
    print(f"已生成可部署发布目录: {output}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as error:
        print(f"错误: {error}", file=sys.stderr)
        raise SystemExit(2)
