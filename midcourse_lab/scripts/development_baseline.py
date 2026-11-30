#!/usr/bin/env python3
"""开发基线包的清单校验、导入描述和共享辅助函数。"""

from __future__ import annotations

import configparser
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path, PurePosixPath
import re
import tarfile
from typing import Iterable

from offline_nvidia_toolkit import OfflineToolkitBundle, OfflineToolkitError, validate_offline_toolkit


RUNTIME_IMAGE_KEYS = {
    "zenoh_router": "midcourse-lab/zenoh-router",
    "simulator": "midcourse-lab/simulator",
    "radar_bridge": "midcourse-lab/radar-bridge",
    "plane": "midcourse-lab/plane",
    "control_api": "midcourse-lab/control-api",
    "console_web": "midcourse-lab/console-web",
}
BASELINE_MANIFEST_NAME = "development-baseline.ini"
DEVELOPMENT_CONFIG_RELATIVE = Path("config/development.ini")
OFFLINE_NVIDIA_TOOLKIT_RELATIVE = Path("host-deps/nvidia-container-toolkit")
SHA256_PATTERN = re.compile(r"[0-9a-f]{64}")


class BaselineError(RuntimeError):
    """开发基线内容不完整或不可信时抛出。"""


@dataclass(frozen=True)
class ImageArchive:
    """一份可导入的运行镜像归档。"""

    key: str
    archive: Path
    relative_archive: str
    sha256: str
    reference: str


@dataclass(frozen=True)
class PlaneBuildCache:
    """可选的 Docker `--cache-from` builder 镜像归档。"""

    archive: Path
    relative_archive: str
    sha256: str
    reference: str


@dataclass(frozen=True)
class BaselineDescription:
    """已通过清单校验、可被导入的开发基线。"""

    root: Path
    project_root: Path
    images: tuple[ImageArchive, ...]
    cache: PlaneBuildCache | None
    offline_nvidia_toolkit: OfflineToolkitBundle | None


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def require_sha256(value: str, description: str) -> str:
    if not SHA256_PATTERN.fullmatch(value):
        raise BaselineError(f"{description} 必须是小写 SHA-256")
    return value


def require_reference(value: str, description: str) -> str:
    if not value or any(character.isspace() for character in value):
        raise BaselineError(f"{description} 必须是无空白的镜像引用")
    return value


def safe_relative_path(value: str, description: str) -> Path:
    """只接受 POSIX 相对路径，防止清单借路径逃出基线根目录。"""
    pure = PurePosixPath(value)
    if not value or pure.is_absolute() or any(part in {"", ".", ".."} for part in pure.parts):
        raise BaselineError(f"{description} 不是安全的相对路径: {value!r}")
    return Path(*pure.parts)


def path_in_root(root: Path, relative: str, description: str) -> Path:
    candidate = root / safe_relative_path(relative, description)
    try:
        candidate.resolve().relative_to(root.resolve())
    except ValueError as error:
        raise BaselineError(f"{description} 逃出了基线目录: {relative}") from error
    return candidate


def read_images_config(path: Path) -> dict[str, str]:
    parser = configparser.ConfigParser(interpolation=None)
    try:
        parser.read_string(path.read_text(encoding="utf-8"))
    except (OSError, configparser.Error) as error:
        raise BaselineError(f"镜像配置无法读取: {path}: {error}") from error
    if not parser.has_section("images"):
        raise BaselineError(f"镜像配置缺少 [images] section: {path}")
    references: dict[str, str] = {}
    for key in RUNTIME_IMAGE_KEYS:
        references[key] = require_reference(
            parser.get("images", key, fallback="").strip(),
            f"镜像配置项 images.{key}",
        )
    return references


def validate_docker_archive_reference(archive: Path, reference: str) -> None:
    """确认 Docker save 归档自身声明了期望 tag，避免旧本地镜像掩盖错误导入。"""
    try:
        with tarfile.open(archive, mode="r:") as bundle:
            manifest_member = next(
                (member for member in bundle if member.name.rstrip("/") == "manifest.json"),
                None,
            )
            if manifest_member is None:
                raise BaselineError(f"镜像归档缺少 manifest.json: {archive}")
            stream = bundle.extractfile(manifest_member)
            if stream is None:
                raise BaselineError(f"镜像归档无法读取 manifest.json: {archive}")
            raw_manifest = json.loads(stream.read().decode("utf-8"))
    except (OSError, tarfile.TarError, UnicodeDecodeError, json.JSONDecodeError) as error:
        raise BaselineError(f"不是有效的 Docker 镜像归档: {archive}") from error
    if not isinstance(raw_manifest, list):
        raise BaselineError(f"镜像归档 manifest.json 格式非法: {archive}")
    tags = {
        tag
        for entry in raw_manifest
        if isinstance(entry, dict) and isinstance(entry.get("RepoTags"), list)
        for tag in entry["RepoTags"]
        if isinstance(tag, str)
    }
    if reference not in tags:
        raise BaselineError(f"镜像归档未声明期望引用 {reference}: {archive.name}")


def _load_runtime_manifest(images_dir: Path) -> tuple[dict, Path, str]:
    manifest_path = images_dir / "manifest.json"
    try:
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise BaselineError(f"未找到有效运行镜像清单: {manifest_path}") from error
    if not isinstance(manifest, dict):
        raise BaselineError("运行镜像清单根节点必须是对象")
    return manifest, manifest_path, sha256(manifest_path)


def validate_runtime_images(project_root: Path, images_dir: Path | None = None) -> tuple[ImageArchive, ...]:
    """校验六份运行归档与 `images.ini` 的一一对应关系。"""
    project_root = project_root.resolve()
    images_dir = (images_dir or project_root / "images").resolve()
    references = read_images_config(project_root / "config" / "images.ini")
    manifest, _, _ = _load_runtime_manifest(images_dir)
    raw_images = manifest.get("images")
    if not isinstance(raw_images, list) or len(raw_images) != len(RUNTIME_IMAGE_KEYS):
        raise BaselineError(f"运行镜像清单必须恰好声明 {len(RUNTIME_IMAGE_KEYS)} 个镜像")

    by_reference: dict[str, tuple[str, str, str]] = {}
    for index, raw in enumerate(raw_images, start=1):
        if not isinstance(raw, dict):
            raise BaselineError(f"运行镜像清单第 {index} 项不是对象")
        archive = raw.get("archive")
        digest = raw.get("sha256")
        reference = raw.get("reference")
        if not isinstance(archive, str) or not isinstance(digest, str) or not isinstance(reference, str):
            raise BaselineError(f"运行镜像清单第 {index} 项不完整")
        relative = safe_relative_path(archive, f"运行镜像清单第 {index} 项 archive")
        if relative.parts[0] != "images":
            raise BaselineError(f"运行镜像清单第 {index} 项 archive 必须位于 images/: {archive}")
        require_sha256(digest, f"运行镜像清单第 {index} 项 sha256")
        require_reference(reference, f"运行镜像清单第 {index} 项 reference")
        if reference in by_reference:
            raise BaselineError(f"运行镜像清单存在重复 reference: {reference}")
        by_reference[reference] = (archive, digest, reference)

    result: list[ImageArchive] = []
    seen_archives: set[str] = set()
    for key, reference in references.items():
        if reference not in by_reference:
            raise BaselineError(f"运行镜像清单未声明 images.{key}: {reference}")
        relative_archive, expected_digest, image_reference = by_reference[reference]
        relative = safe_relative_path(relative_archive, f"images.{key} archive")
        source = images_dir / relative.relative_to("images")
        try:
            source.resolve().relative_to(images_dir)
        except ValueError as error:
            raise BaselineError(f"images.{key} archive 逃出了镜像目录: {relative_archive}") from error
        if not source.is_file():
            raise BaselineError(f"运行镜像归档不存在: {source}")
        if relative_archive in seen_archives:
            raise BaselineError(f"运行镜像清单存在重复 archive: {relative_archive}")
        seen_archives.add(relative_archive)
        actual_digest = sha256(source)
        if actual_digest != expected_digest:
            raise BaselineError(
                f"运行镜像归档校验失败: {source.name}；预期 {expected_digest}，实际 {actual_digest}"
            )
        validate_docker_archive_reference(source, image_reference)
        result.append(
            ImageArchive(
                key=key,
                archive=source,
                relative_archive=relative_archive,
                sha256=expected_digest,
                reference=image_reference,
            )
        )
    return tuple(result)


def runtime_manifest_sha256(images_dir: Path) -> str:
    _, manifest_path, digest = _load_runtime_manifest(images_dir)
    if not manifest_path.is_file():
        raise BaselineError(f"运行镜像清单不存在: {manifest_path}")
    return digest


def render_development_config(cache_reference: str) -> str:
    return "\n".join(
        [
            "; 开发基线的 plane 构建缓存。由 scripts/package_development_workspace.py 生成。",
            "; build_dev_plane.py 在本地已导入该镜像时自动传入 --cache-from；缺失时会安全降级。",
            "[plane_build]",
            f"cache_from = {cache_reference}",
            "",
        ]
    )


def read_plane_cache_reference(path: Path) -> str | None:
    if not path.is_file():
        return None
    parser = configparser.ConfigParser(interpolation=None)
    try:
        parser.read_string(path.read_text(encoding="utf-8"))
    except (OSError, configparser.Error) as error:
        raise BaselineError(f"开发缓存配置无法读取: {path}: {error}") from error
    if not parser.has_section("plane_build"):
        raise BaselineError(f"开发缓存配置缺少 [plane_build] section: {path}")
    return require_reference(
        parser.get("plane_build", "cache_from", fallback="").strip(),
        "开发缓存配置项 plane_build.cache_from",
    )


def render_baseline_manifest(
    *,
    development_lock_sha256: str,
    source_lock_sha256: str,
    algorithm_tree_sha256: str,
    images_config_sha256: str,
    runtime_manifest_sha256: str,
    images: Iterable[ImageArchive],
    cache: PlaneBuildCache | None,
) -> str:
    """渲染稳定的 INI 基线清单；不含构建时间，便于比较与复核。"""
    images = tuple(images)
    lines = [
        "; 可迁移开发基线校验清单。由 scripts/package_development_workspace.py 生成。",
        "; 此清单独立于运行发布 images/manifest.json，不会被 package_release.py 使用。",
        "[format]",
        "name = midcourse_lab_development_baseline",
        "version = 1",
        "",
        "[workspace]",
        "project_directory = midcourse_lab",
        "development_lock = development-lock.ini",
        f"development_lock_sha256 = {development_lock_sha256}",
        "source_lock = midcourse_lab/sources/source-lock.ini",
        f"source_lock_sha256 = {source_lock_sha256}",
        "algorithm_tree = midcourse_lab/sources/algorithm/midcourse_alg",
        f"algorithm_tree_sha256 = {algorithm_tree_sha256}",
        "images_config = midcourse_lab/config/images.ini",
        f"images_config_sha256 = {images_config_sha256}",
        "",
        "[runtime_images]",
        "manifest = midcourse_lab/images/manifest.json",
        f"manifest_sha256 = {runtime_manifest_sha256}",
        f"image_count = {len(images)}",
        "",
    ]
    for image in images:
        lines.extend(
            [
                f"[image.{image.key}]",
                f"archive = midcourse_lab/{image.relative_archive}",
                f"sha256 = {image.sha256}",
                f"reference = {image.reference}",
                "",
            ]
        )
    if cache is not None:
        lines.extend(
            [
                "[plane_build_cache]",
                "included = true",
                f"archive = {cache.relative_archive}",
                f"sha256 = {cache.sha256}",
                f"reference = {cache.reference}",
                "config = midcourse_lab/config/development.ini",
                "",
            ]
        )
    else:
        lines.extend(["[plane_build_cache]", "included = false", ""])
    return "\n".join(lines)


def _read_baseline_parser(root: Path) -> configparser.ConfigParser:
    manifest_path = root / BASELINE_MANIFEST_NAME
    parser = configparser.ConfigParser(interpolation=None)
    try:
        parser.read_string(manifest_path.read_text(encoding="utf-8"))
    except (OSError, configparser.Error) as error:
        raise BaselineError(f"未找到有效开发基线清单: {manifest_path}") from error
    if parser.get("format", "name", fallback="") != "midcourse_lab_development_baseline":
        raise BaselineError("开发基线清单格式名称不匹配")
    if parser.get("format", "version", fallback="") != "1":
        raise BaselineError("不支持的开发基线清单版本")
    return parser


def _required(parser: configparser.ConfigParser, section: str, key: str) -> str:
    value = parser.get(section, key, fallback="").strip()
    if not value:
        raise BaselineError(f"开发基线清单缺少 {section}.{key}")
    return value


def _validate_checksum(root: Path, relative: str, expected: str, description: str) -> Path:
    require_sha256(expected, f"{description} sha256")
    path = path_in_root(root, relative, description)
    if not path.is_file():
        raise BaselineError(f"{description} 不存在: {path}")
    actual = sha256(path)
    if actual != expected:
        raise BaselineError(f"{description} 校验失败: {path.name}")
    return path


def validate_baseline(root: Path) -> BaselineDescription:
    """验证基线清单、源码锁与运行镜像；不调用 Docker，也不修改文件。"""
    root = root.expanduser().resolve()
    parser = _read_baseline_parser(root)
    workspace = "workspace"
    project_relative = _required(parser, workspace, "project_directory")
    if project_relative != "midcourse_lab":
        raise BaselineError("开发基线 project_directory 必须为 midcourse_lab")
    project_root = path_in_root(root, project_relative, "workspace.project_directory")
    if not project_root.is_dir():
        raise BaselineError(f"开发基线工程目录不存在: {project_root}")

    _validate_checksum(
        root,
        _required(parser, workspace, "development_lock"),
        _required(parser, workspace, "development_lock_sha256"),
        "开发来源锁定文件",
    )
    _validate_checksum(
        root,
        _required(parser, workspace, "source_lock"),
        _required(parser, workspace, "source_lock_sha256"),
        "源码输入锁定文件",
    )
    algorithm_tree = path_in_root(
        root,
        _required(parser, workspace, "algorithm_tree"),
        "算法源码目录",
    )
    if algorithm_tree != project_root / "sources" / "algorithm" / "midcourse_alg" or not algorithm_tree.is_dir():
        raise BaselineError("开发基线算法源码目录必须为 midcourse_lab/sources/algorithm/midcourse_alg")
    require_sha256(_required(parser, workspace, "algorithm_tree_sha256"), "算法源码树 sha256")
    images_config = _validate_checksum(
        root,
        _required(parser, workspace, "images_config"),
        _required(parser, workspace, "images_config_sha256"),
        "镜像配置文件",
    )
    if images_config != project_root / "config" / "images.ini":
        raise BaselineError("开发基线镜像配置必须为 midcourse_lab/config/images.ini")

    runtime_section = "runtime_images"
    manifest_path = _validate_checksum(
        root,
        _required(parser, runtime_section, "manifest"),
        _required(parser, runtime_section, "manifest_sha256"),
        "运行镜像清单",
    )
    if manifest_path != project_root / "images" / "manifest.json":
        raise BaselineError("开发基线运行镜像清单必须为 midcourse_lab/images/manifest.json")
    try:
        count = int(_required(parser, runtime_section, "image_count"))
    except ValueError as error:
        raise BaselineError("开发基线 runtime_images.image_count 必须是整数") from error
    if count != len(RUNTIME_IMAGE_KEYS):
        raise BaselineError(f"开发基线必须包含 {len(RUNTIME_IMAGE_KEYS)} 个运行镜像")

    runtime_images = validate_runtime_images(project_root)
    if len(runtime_images) != count:
        raise BaselineError("开发基线运行镜像数量与清单不一致")
    for image in runtime_images:
        section = f"image.{image.key}"
        if not parser.has_section(section):
            raise BaselineError(f"开发基线清单缺少 [{section}]")
        expected_archive = _required(parser, section, "archive")
        expected_sha = require_sha256(_required(parser, section, "sha256"), f"{section}.sha256")
        expected_reference = require_reference(_required(parser, section, "reference"), f"{section}.reference")
        if expected_archive != f"midcourse_lab/{image.relative_archive}" or expected_sha != image.sha256 or expected_reference != image.reference:
            raise BaselineError(f"开发基线清单与运行镜像不一致: {image.key}")

    cache: PlaneBuildCache | None = None
    included = parser.get("plane_build_cache", "included", fallback="").strip()
    if included not in {"true", "false"}:
        raise BaselineError("开发基线 plane_build_cache.included 必须是 true 或 false")
    if included == "true":
        cache_section = "plane_build_cache"
        cache_path = _validate_checksum(
            root,
            _required(parser, cache_section, "archive"),
            _required(parser, cache_section, "sha256"),
            "plane 构建缓存归档",
        )
        cache_reference = require_reference(
            _required(parser, cache_section, "reference"),
            "plane 构建缓存 reference",
        )
        validate_docker_archive_reference(cache_path, cache_reference)
        development_config = path_in_root(
            root,
            _required(parser, cache_section, "config"),
            "plane 构建缓存 config",
        )
        if development_config != project_root / DEVELOPMENT_CONFIG_RELATIVE:
            raise BaselineError("plane 构建缓存配置必须为 midcourse_lab/config/development.ini")
        if read_plane_cache_reference(development_config) != cache_reference:
            raise BaselineError("plane 构建缓存配置与开发基线清单不一致")
        cache = PlaneBuildCache(
            archive=cache_path,
            relative_archive=_required(parser, cache_section, "archive"),
            sha256=_required(parser, cache_section, "sha256"),
            reference=cache_reference,
        )
    elif (project_root / DEVELOPMENT_CONFIG_RELATIVE).exists():
        raise BaselineError("未声明 plane 构建缓存时不得携带 config/development.ini")

    offline_nvidia_toolkit: OfflineToolkitBundle | None = None
    toolkit_root = root / OFFLINE_NVIDIA_TOOLKIT_RELATIVE
    if toolkit_root.exists():
        if not toolkit_root.is_dir():
            raise BaselineError(f"NVIDIA Container Toolkit 离线包路径不是目录: {toolkit_root}")
        try:
            offline_nvidia_toolkit = validate_offline_toolkit(toolkit_root)
        except OfflineToolkitError as error:
            raise BaselineError(str(error)) from error

    return BaselineDescription(
        root=root,
        project_root=project_root,
        images=runtime_images,
        cache=cache,
        offline_nvidia_toolkit=offline_nvidia_toolkit,
    )
