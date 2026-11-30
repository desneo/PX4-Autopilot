#!/usr/bin/env python3
"""快速构建包含当前中制导算法的 plane 开发镜像。"""

from __future__ import annotations

import argparse
import configparser
from datetime import datetime, timezone
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import uuid

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from development_baseline import BaselineError, read_plane_cache_reference


ROOT = Path(__file__).resolve().parents[1]
IMAGES_CONFIG = ROOT / "config" / "images.ini"
DEVELOPMENT_CONFIG = ROOT / "config" / "development.ini"
PLANE_REPOSITORY = "midcourse-lab/plane"
IMAGE_CONFIG_KEYS = (
    "zenoh_router",
    "simulator",
    "radar_bridge",
    "plane",
    "control_api",
    "console_web",
)
TAG_PATTERN = re.compile(r"dev-[A-Za-z0-9][A-Za-z0-9._-]{0,59}")
SECTION_PATTERN = re.compile(r"^\s*\[([^]]+)]\s*(?:[;#].*)?$")
PLANE_LINE_PATTERN = re.compile(r"^(\s*plane\s*=\s*)\S+\s*$", re.IGNORECASE)


class DevBuildError(RuntimeError):
    """快速构建前置条件或构建过程不满足时抛出。"""


def positive_jobs(value: str) -> int:
    try:
        jobs = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("jobs 必须是正整数") from error
    if jobs < 1:
        raise argparse.ArgumentTypeError("jobs 必须大于或等于 1")
    return jobs


def generated_tag() -> str:
    """生成不与本次以外构建共用的开发 tag。"""
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return f"dev-{stamp}-{uuid.uuid4().hex[:8]}"


def validate_tag(tag: str) -> str:
    if not TAG_PATTERN.fullmatch(tag):
        raise DevBuildError("tag 必须以 dev- 开头，且只能包含字母、数字、点、下划线和连字符")
    return tag


def image_reference(tag: str) -> str:
    return f"{PLANE_REPOSITORY}:{tag}"


def require_build_inputs(root: Path) -> None:
    required = (
        root / "services" / "flight" / "Dockerfile",
        root / "sources" / "algorithm" / "midcourse_alg" / "CMakeLists.txt",
        root / "sources" / "onboard" / "CMakeLists.txt",
        root / "sources" / "common" / "common_include" / "algorithm" / "midcourse_alg.h",
        root / "sources" / "thirdparty" / "common",
        root / "config" / "images.ini",
    )
    missing = [str(path) for path in required if not path.exists()]
    if missing:
        raise DevBuildError(f"快速构建输入不完整: {'、'.join(missing)}")


def read_image_references(path: Path) -> dict[str, str]:
    parser = configparser.ConfigParser(interpolation=None)
    try:
        parser.read_string(path.read_text(encoding="utf-8"))
    except (OSError, configparser.Error) as error:
        raise DevBuildError(f"镜像配置无法读取: {path}: {error}") from error
    if not parser.has_section("images"):
        raise DevBuildError("镜像配置缺少 [images] section")
    references: dict[str, str] = {}
    for key in IMAGE_CONFIG_KEYS:
        reference = parser.get("images", key, fallback="").strip()
        if not reference or any(character.isspace() for character in reference):
            raise DevBuildError(f"镜像配置项 images.{key} 必须是无空白的镜像引用")
        references[key] = reference
    return references


def update_plane_reference(path: Path, reference: str) -> None:
    """只替换 [images] 中的 plane，保留其余原始配置行。"""
    read_image_references(path)
    lines = path.read_text(encoding="utf-8").splitlines(keepends=True)
    section = ""
    replacements = 0
    updated: list[str] = []
    for line in lines:
        match = SECTION_PATTERN.match(line.rstrip("\r\n"))
        if match:
            section = match.group(1).lower()
            updated.append(line)
            continue
        if section == "images":
            plane_match = PLANE_LINE_PATTERN.match(line.rstrip("\r\n"))
            if plane_match:
                newline = "\r\n" if line.endswith("\r\n") else "\n"
                updated.append(f"{plane_match.group(1)}{reference}{newline}")
                replacements += 1
                continue
        updated.append(line)
    if replacements != 1:
        raise DevBuildError("镜像配置中的 [images].plane 必须且只能出现一次")

    temporary = path.with_name(f".{path.name}.{uuid.uuid4().hex}.tmp")
    try:
        temporary.write_text("".join(updated), encoding="utf-8")
        os.chmod(temporary, path.stat().st_mode)
        os.replace(temporary, path)
    except OSError as error:
        raise DevBuildError(f"无法更新镜像配置: {path}: {error}") from error
    finally:
        if temporary.exists():
            temporary.unlink()


def command_for_build(docker: str, reference: str, jobs: int, cache_from: str | None = None) -> list[str]:
    command = [
        docker,
        "build",
        "--build-arg",
        f"BUILD_JOBS={jobs}",
    ]
    if cache_from is not None:
        command.extend(["--cache-from", cache_from])
    command.extend(
        [
            "--target",
            "plane",
            "--tag",
            reference,
            "--file",
            "services/flight/Dockerfile",
            ".",
        ]
    )
    return command


def image_exists(docker: str, reference: str) -> bool:
    result = subprocess.run(
        [docker, "image", "inspect", reference],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )
    return result.returncode == 0


def configured_plane_build_cache(root: Path) -> str | None:
    try:
        return read_plane_cache_reference(root / "config" / "development.ini")
    except BaselineError as error:
        raise DevBuildError(str(error)) from error


def build_plane(args: argparse.Namespace, *, root: Path = ROOT) -> str:
    root = root.resolve()
    if platform.machine().lower() not in {"x86_64", "amd64"}:
        raise DevBuildError("只能在 x86_64 开发机构建 plane 镜像")
    require_build_inputs(root)
    tag = validate_tag(args.tag) if args.tag else generated_tag()
    reference = image_reference(tag)
    configured_cache = configured_plane_build_cache(root)
    command = command_for_build("docker", reference, args.jobs, configured_cache)

    if args.dry_run:
        print(f"演练: 将构建 plane 开发镜像: {reference}")
        if configured_cache is not None:
            print(f"演练: 将尝试使用开发基线 plane 构建缓存: {configured_cache}")
        print("演练: 不会调用 Docker，也不会修改 config/images.ini")
        print("演练命令:", " ".join(command))
        return reference

    docker = shutil.which("docker")
    if docker is None:
        raise DevBuildError("未找到 docker")
    cache_from = configured_cache
    if cache_from is not None and not image_exists(docker, cache_from):
        print(f"警告: 开发基线 plane 构建缓存尚未导入，继续执行无缓存构建: {cache_from}")
        cache_from = None
    command = command_for_build(docker, reference, args.jobs, cache_from)
    if args.tag and image_exists(docker, reference):
        raise DevBuildError(f"开发镜像 tag 已存在，拒绝覆盖: {reference}")

    print(f"开始快速构建 plane 开发镜像: {reference}", flush=True)
    print("本次不会构建 PX4/Gazebo simulator 镜像。", flush=True)
    print("执行:", " ".join(command), flush=True)
    result = subprocess.run(command, cwd=root, check=False)
    if result.returncode != 0:
        raise DevBuildError(f"plane 镜像构建或内置 CTest 失败，退出码 {result.returncode}")
    update_plane_reference(root / "config" / "images.ini", reference)
    print(f"完成: plane 开发镜像已构建并通过内置 CTest: {reference}")
    print("完成: 已仅更新 config/images.ini 的 images.plane，其余镜像引用保持不变。")
    print("下一步: python3 scripts/labctl.py up")
    return reference


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", help="唯一开发 tag；必须以 dev- 开头，默认自动生成")
    parser.add_argument("--jobs", type=positive_jobs, default=2, help="镜像内编译并行数，默认 2")
    parser.add_argument("--dry-run", action="store_true", help="校验输入并输出构建计划，不调用 Docker 或修改配置")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        build_plane(args)
    except DevBuildError as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
