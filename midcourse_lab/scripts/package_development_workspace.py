#!/usr/bin/env python3
"""打包可迁移的中制导算法开发工作区，不修改任何输入工作树。"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from development_baseline import (
    BASELINE_MANIFEST_NAME,
    DEVELOPMENT_CONFIG_RELATIVE,
    BaselineError,
    ImageArchive,
    PlaneBuildCache,
    render_baseline_manifest,
    render_development_config,
    sha256 as baseline_sha256,
    validate_docker_archive_reference,
    validate_runtime_images,
)
from offline_nvidia_toolkit import OfflineToolkitBundle, OfflineToolkitError, fingerprint as toolkit_fingerprint, validate_offline_toolkit


ROOT = Path(__file__).resolve().parents[1]
PX4_MARKER = Path("scenarios/02_rocket_two_axis_pod/start.sh")
ASSETS_MARKER = Path("worlds")
SOURCE_LOCK = Path("sources/source-lock.ini")
ALGORITHM_TREE = Path("sources/algorithm/midcourse_alg")
DEVELOPMENT_GIT_REPOSITORIES = (
    Path("sources/algorithm/midcourse_alg"),
    Path("sources/onboard"),
    Path("sources/common"),
)
COMMON_IGNORED_NAMES = frozenset({
    ".cache",
    ".git",
    ".pytest_cache",
    ".venv",
    ".venv-linux",
    "__pycache__",
    "build",
    "logs",
})
PROJECT_GENERATED_DIRECTORIES = frozenset({".release-context", "dist", "images", "runtime"})


def is_common_ignored_name(name: str) -> bool:
    """识别固定缓存目录和带用途后缀的 Python 虚拟环境。"""
    return name in COMMON_IGNORED_NAMES or name.startswith(".venv-")


class BundleError(RuntimeError):
    """可直接展示给开发人员的开发工作区打包错误。"""


@dataclass(frozen=True)
class GitProvenance:
    """输入工作树的 Git 来源；无 Git 元数据时使用 unavailable/unknown。"""

    head: str
    dirty: str
    changed_paths: tuple[str, ...]


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def hash_field(digest, value: bytes) -> None:
    """以长度前缀写入字段，避免路径与内容拼接产生歧义。"""
    digest.update(len(value).to_bytes(8, byteorder="big"))
    digest.update(value)


def tree_sha256(root: Path) -> str:
    """计算算法树的确定性哈希，包含相对路径、普通文件内容及符号链接目标。"""
    if not root.is_dir():
        raise BundleError(f"算法源码目录不存在: {root}")
    digest = hashlib.sha256(b"midcourse-lab-algorithm-tree-v1\0")

    def visit(directory: Path) -> None:
        for entry in sorted(directory.iterdir(), key=lambda item: os.fsencode(item.name)):
            if is_common_ignored_name(entry.name):
                continue
            relative_path = entry.relative_to(root).as_posix().encode("utf-8", errors="surrogateescape")
            if entry.is_symlink():
                digest.update(b"L")
                hash_field(digest, relative_path)
                hash_field(digest, os.fsencode(os.readlink(entry)))
            elif entry.is_dir():
                visit(entry)
            elif entry.is_file():
                digest.update(b"F")
                hash_field(digest, relative_path)
                expected_size = entry.stat().st_size
                digest.update(expected_size.to_bytes(8, byteorder="big"))
                copied_size = 0
                with entry.open("rb") as stream:
                    for block in iter(lambda: stream.read(1024 * 1024), b""):
                        digest.update(block)
                        copied_size += len(block)
                if copied_size != expected_size or entry.stat().st_size != expected_size:
                    raise BundleError(f"计算算法树哈希时文件发生变化: {entry}")
            else:
                raise BundleError(f"算法源码树包含不支持的条目: {entry}")

    visit(root)
    return digest.hexdigest()


def is_relative_to(path: Path, parent: Path) -> bool:
    try:
        path.relative_to(parent)
    except ValueError:
        return False
    return True


def git_output(directory: Path, arguments: list[str]) -> bytes | None:
    """执行只读 Git 查询；目录不是 Git 工作树或未安装 Git 时返回 None。"""
    environment = os.environ.copy()
    environment["GIT_OPTIONAL_LOCKS"] = "0"
    try:
        result = subprocess.run(
            ["git", "-C", str(directory), *arguments],
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            env=environment,
        )
    except FileNotFoundError:
        return None
    return result.stdout if result.returncode == 0 else None


def decode_git_paths(status: bytes) -> tuple[str, ...]:
    """解析 porcelain v1 -z 输出，同时保留重命名的旧、新路径。"""
    entries = status.split(b"\0")
    paths: set[str] = set()
    index = 0
    while index < len(entries):
        entry = entries[index]
        index += 1
        if not entry:
            continue
        if len(entry) < 4 or entry[2:3] != b" ":
            return ()
        code = entry[:2]
        paths.add(entry[3:].decode("utf-8", errors="surrogateescape"))
        if b"R" in code or b"C" in code:
            if index >= len(entries) or not entries[index]:
                return ()
            paths.add(entries[index].decode("utf-8", errors="surrogateescape"))
            index += 1
    return tuple(sorted(paths))


def collect_git_provenance(directory: Path) -> GitProvenance:
    """获取 HEAD、脏状态与变更路径，不会写入或刷新 Git 元数据。"""
    head_bytes = git_output(directory, ["rev-parse", "--verify", "HEAD"])
    if head_bytes is None:
        return GitProvenance(head="unavailable", dirty="unknown", changed_paths=())

    status = git_output(directory, ["status", "--porcelain=v1", "-z", "--untracked-files=all"])
    if status is None:
        return GitProvenance(
            head=head_bytes.decode("ascii", errors="replace").strip(),
            dirty="unknown",
            changed_paths=(),
        )
    changed_paths = decode_git_paths(status)
    if status and not changed_paths:
        return GitProvenance(
            head=head_bytes.decode("ascii", errors="replace").strip(),
            dirty="unknown",
            changed_paths=(),
        )
    return GitProvenance(
        head=head_bytes.decode("ascii", errors="replace").strip(),
        dirty="true" if changed_paths else "false",
        changed_paths=changed_paths,
    )


def make_project_ignore(project_root: Path):
    """保留三个可迭代源码仓库的 Git 元数据，去除其他构建与运行产物。"""

    repository_roots = {project_root / relative for relative in DEVELOPMENT_GIT_REPOSITORIES}

    def ignore(directory: str, names: list[str]) -> set[str]:
        current = Path(directory).resolve()
        ignored = {name for name in names if is_common_ignored_name(name)}
        if current in repository_roots:
            ignored.discard(".git")
        if current == project_root:
            ignored.update(PROJECT_GENERATED_DIRECTORIES.intersection(names))
        if current == project_root / "config":
            ignored.update({"lab.toml", "development.ini"}.intersection(names))
        return ignored

    return ignore


def make_input_ignore(project_root: Path):
    """忽略 Git 与缓存；PX4 内嵌的 midcourse_lab 会单独复制，避免递归重复。"""

    def ignore(directory: str, names: list[str]) -> set[str]:
        current = Path(directory).resolve()
        ignored = {name for name in names if is_common_ignored_name(name)}
        for name in names:
            candidate = (current / name).resolve()
            if candidate == project_root or is_relative_to(project_root, candidate):
                ignored.add(name)
        return ignored

    return ignore


def copy_placeholder(source_root: Path, destination_root: Path, relative_path: Path) -> None:
    """恢复被整体忽略的空目录占位文件，保持目标工作区结构完整。"""
    source = source_root / relative_path
    if source.is_file():
        destination = destination_root / relative_path
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)


def validate_inputs(project_root: Path, px4_dir: Path, assets_root: Path, output: Path) -> None:
    if not (project_root / SOURCE_LOCK).is_file():
        raise BundleError(f"项目缺少输入锁定文件: {project_root / SOURCE_LOCK}")
    if not (project_root / ALGORITHM_TREE).is_dir():
        raise BundleError(f"项目缺少算法源码目录: {project_root / ALGORITHM_TREE}")
    if not (px4_dir / PX4_MARKER).is_file():
        raise BundleError(f"不是所需的 PX4 工作树: {px4_dir}")
    if not (assets_root / ASSETS_MARKER).is_dir():
        raise BundleError(f"不是所需的 Gazebo 资产工作树: {assets_root}")
    if output.exists():
        raise BundleError(f"拒绝覆盖已有开发工作区: {output}")
    for source in (project_root, px4_dir, assets_root):
        if output == source or is_relative_to(output, source):
            raise BundleError(f"输出目录不能位于输入工作树内: {output}")
        if is_relative_to(source, output):
            raise BundleError(f"输出目录不能包含输入工作树: {output}")


def optional_plane_build_cache(archive: Path | None, reference: str | None) -> PlaneBuildCache | None:
    """校验用户显式提供的 builder 镜像归档，不把它混入运行镜像清单。"""
    if archive is None and reference is None:
        return None
    if archive is None or reference is None:
        raise BundleError("plane 构建缓存必须同时提供 --plane-build-cache 和 --plane-build-cache-reference")
    archive = archive.expanduser().resolve()
    if not archive.is_file():
        raise BundleError(f"plane 构建缓存归档不存在: {archive}")
    if any(character.isspace() for character in reference) or not reference:
        raise BundleError("plane 构建缓存镜像引用必须非空且不含空白")
    try:
        validate_docker_archive_reference(archive, reference)
    except BaselineError as error:
        raise BundleError(str(error)) from error
    return PlaneBuildCache(
        archive=archive,
        relative_archive=f"midcourse_lab/images/{archive.name}",
        sha256=baseline_sha256(archive),
        reference=reference,
    )


def ini_value(value: str) -> str:
    """保证常规路径值不跨行，避免损坏 INI 结构。"""
    return value.replace("\\", "\\\\").replace("\r", "\\r").replace("\n", "\\n")


def render_development_lock(
    project_root: Path,
    px4_dir: Path,
    assets_root: Path,
    px4_provenance: GitProvenance,
    assets_provenance: GitProvenance,
    source_lock_checksum: str,
    algorithm_tree_checksum: str,
) -> str:
    """生成不含时间戳的锁定文件，使相同输入得到稳定的来源描述。"""
    lines = [
        "; 可迁移算法开发工作区的输入锁定。由 scripts/package_development_workspace.py 生成。",
        "; PX4、Gazebo 与项目外层 Git 元数据不会复制；三个 plane 源码仓库保留 Git 元数据供目标机迭代。",
        "[format]",
        "name = midcourse_lab_development_lock",
        "version = 1",
        "",
        "[project]",
        "directory = midcourse_lab",
        f"sources_lock_file = {SOURCE_LOCK.as_posix()}",
        f"sources_lock_sha256 = {source_lock_checksum}",
        f"algorithm_tree = {ALGORITHM_TREE.as_posix()}",
        f"algorithm_tree_sha256 = {algorithm_tree_checksum}",
        "",
    ]
    for section_name, source, bundle_directory, provenance in (
        ("px4", px4_dir, "PX4-Autopilot", px4_provenance),
        ("assets", assets_root, "px4-gazebo-assets", assets_provenance),
    ):
        lines.extend(
            [
                f"[{section_name}]",
                f"directory = {bundle_directory}",
                f"origin_path = {ini_value(str(source))}",
                f"git_head = {provenance.head}",
                f"git_dirty = {provenance.dirty}",
                f"changed_paths_json = {json.dumps(provenance.changed_paths, ensure_ascii=False)}",
                "",
            ]
        )
    return "\n".join(lines)


def print_plan(
    project_root: Path,
    px4_dir: Path,
    assets_root: Path,
    output: Path,
    dry_run: bool,
    *,
    runtime_images_dir: Path | None,
    plane_build_cache: PlaneBuildCache | None,
    offline_nvidia_toolkit: OfflineToolkitBundle | None,
) -> None:
    print("开发工作区打包计划:")
    print(f"  项目: {project_root}")
    print(f"  PX4: {px4_dir}")
    print(f"  Gazebo 资产: {assets_root}")
    print(f"  输出: {output}")
    print("  将排除: 外层/PX4/Gazebo 的 .git、build、logs、缓存、Python 虚拟环境、.release-context、images、dist、runtime")
    print("  将保留: midcourse_alg、onboard、common 三个源码仓库的 Git 元数据")
    if runtime_images_dir is None:
        print("  运行镜像: 未指定；将生成仅含源码的开发工作区。")
    else:
        print(f"  运行镜像: {runtime_images_dir}（将校验并复制六份 OCI 归档）")
    if plane_build_cache is not None:
        print(f"  plane 构建缓存: {plane_build_cache.archive}（{plane_build_cache.reference}）")
    if offline_nvidia_toolkit is not None:
        print(f"  NVIDIA Toolkit 离线包: {offline_nvidia_toolkit.root}（{len(offline_nvidia_toolkit.packages)} 个 .deb）")
    if dry_run:
        print("演练模式：不会创建或修改任何文件。")


def rewrite_portable_symlinks(
    source_root: Path,
    destination_root: Path,
    input_destinations: tuple[tuple[Path, Path], ...],
) -> None:
    """将指向三份输入树的绝对/跨树链接改写为 bundle 内相对链接。

    真实 PX4 与资产工作树含有少量绝对链接。原样复制会让新开发机仍指向构建机路径；
    无法映射到三份受控输入树的链接则拒绝打包，避免输出表面成功但不可复现的 bundle。
    """
    source_root = source_root.resolve()
    destination_root = destination_root.resolve()
    ordered_inputs = tuple(sorted(input_destinations, key=lambda item: len(item[0].parts), reverse=True))
    for directory, _, filenames in os.walk(destination_root, followlinks=False):
        current = Path(directory)
        names = [*filenames]
        for child in current.iterdir():
            if child.is_symlink() and child.name not in names:
                names.append(child.name)
        for name in names:
            destination_link = current / name
            if not destination_link.is_symlink():
                continue
            source_link = source_root / destination_link.relative_to(destination_root)
            raw_target = os.readlink(destination_link)
            resolved_target = (source_link.parent / raw_target).resolve()
            mapped_target: Path | None = None
            for input_root, input_destination in ordered_inputs:
                try:
                    relative_target = resolved_target.relative_to(input_root)
                except ValueError:
                    continue
                mapped_target = input_destination / relative_target
                break
            if mapped_target is None:
                raise BundleError(f"发现无法迁移的符号链接: {source_link} -> {raw_target}")
            relative_target = os.path.relpath(mapped_target, start=destination_link.parent)
            destination_link.unlink()
            destination_link.symlink_to(relative_target)


def create_bundle(
    project_root: Path,
    px4_dir: Path,
    assets_root: Path,
    output: Path,
    *,
    runtime_images_dir: Path | None = None,
    plane_build_cache: Path | None = None,
    plane_build_cache_reference: str | None = None,
    offline_nvidia_toolkit_dir: Path | None = None,
    dry_run: bool = False,
) -> Path:
    """创建 bundle；所有写入均在输出目录，输入项目及两份源码树只读。"""
    project_root = project_root.expanduser().resolve()
    px4_dir = px4_dir.expanduser().resolve()
    assets_root = assets_root.expanduser().resolve()
    output = output.expanduser().resolve()
    validate_inputs(project_root, px4_dir, assets_root, output)
    cache_before = optional_plane_build_cache(plane_build_cache, plane_build_cache_reference)
    toolkit_before: OfflineToolkitBundle | None = None
    if offline_nvidia_toolkit_dir is not None:
        try:
            toolkit_before = validate_offline_toolkit(offline_nvidia_toolkit_dir)
        except OfflineToolkitError as error:
            raise BundleError(str(error)) from error
    runtime_before: tuple[ImageArchive, ...] | None = None
    if runtime_images_dir is not None:
        runtime_images_dir = runtime_images_dir.expanduser().resolve()
        try:
            runtime_before = validate_runtime_images(project_root, runtime_images_dir)
        except BaselineError as error:
            raise BundleError(str(error)) from error
        if cache_before is not None and any(image.archive.name == cache_before.archive.name for image in runtime_before):
            raise BundleError("plane 构建缓存归档名称不能与运行镜像归档重复")
    elif cache_before is not None:
        raise BundleError("携带 plane 构建缓存时必须同时提供 --runtime-images-dir")
    if toolkit_before is not None and runtime_before is None:
        raise BundleError("携带 NVIDIA Toolkit 离线包时必须同时提供 --runtime-images-dir")
    print_plan(
        project_root,
        px4_dir,
        assets_root,
        output,
        dry_run,
        runtime_images_dir=runtime_images_dir,
        plane_build_cache=cache_before,
        offline_nvidia_toolkit=toolkit_before,
    )

    source_lock_before = sha256(project_root / SOURCE_LOCK)
    algorithm_tree_before = tree_sha256(project_root / ALGORITHM_TREE)
    px4_before = collect_git_provenance(px4_dir)
    assets_before = collect_git_provenance(assets_root)
    if dry_run:
        return output

    output.parent.mkdir(parents=True, exist_ok=True)
    staging = Path(tempfile.mkdtemp(prefix=f".{output.name}.incomplete-", dir=output.parent))
    try:
        print("复制 midcourse_lab 开发工程…", flush=True)
        project_destination = staging / "midcourse_lab"
        shutil.copytree(project_root, project_destination, symlinks=True, ignore=make_project_ignore(project_root))
        copy_placeholder(project_root, project_destination, Path("runtime/.gitkeep"))
        if runtime_before is None:
            copy_placeholder(project_root, project_destination, Path("images/.gitkeep"))

        print("复制 PX4 源码快照…", flush=True)
        px4_destination = staging / "PX4-Autopilot"
        shutil.copytree(px4_dir, px4_destination, symlinks=True, ignore=make_input_ignore(project_root))
        print("复制 Gazebo 资产快照…", flush=True)
        assets_destination = staging / "px4-gazebo-assets"
        shutil.copytree(assets_root, assets_destination, symlinks=True, ignore=make_input_ignore(project_root))

        input_destinations = (
            (project_root, project_destination),
            (px4_dir, px4_destination),
            (assets_root, assets_destination),
        )
        print("重写工作区内可迁移的符号链接…", flush=True)
        for source, destination in input_destinations:
            rewrite_portable_symlinks(source, destination, input_destinations)

        toolkit_after: OfflineToolkitBundle | None = None
        if toolkit_before is not None:
            print("复制 NVIDIA Container Toolkit 离线包…", flush=True)
            destination_toolkit = staging / "host-deps" / "nvidia-container-toolkit"
            shutil.copytree(toolkit_before.root, destination_toolkit, symlinks=True)
            try:
                toolkit_after = validate_offline_toolkit(destination_toolkit)
            except OfflineToolkitError as error:
                raise BundleError(str(error)) from error

        runtime_after: tuple[ImageArchive, ...] | None = None
        cache_after: PlaneBuildCache | None = None
        if runtime_before is not None:
            assert runtime_images_dir is not None
            print("复制并校验开发基线运行镜像…", flush=True)
            destination_images = project_destination / "images"
            destination_images.mkdir(parents=True, exist_ok=True)
            shutil.copy2(runtime_images_dir / "manifest.json", destination_images / "manifest.json")
            for image in runtime_before:
                destination_archive = destination_images / Path(image.relative_archive).relative_to("images")
                destination_archive.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(image.archive, destination_archive)
            if cache_before is not None:
                destination_cache = destination_images / cache_before.archive.name
                shutil.copy2(cache_before.archive, destination_cache)
                cache_after = PlaneBuildCache(
                    archive=destination_cache,
                    relative_archive=f"midcourse_lab/images/{destination_cache.name}",
                    sha256=cache_before.sha256,
                    reference=cache_before.reference,
                )
                (project_destination / DEVELOPMENT_CONFIG_RELATIVE).write_text(
                    render_development_config(cache_before.reference), encoding="utf-8"
                )
            try:
                runtime_after = validate_runtime_images(project_destination)
            except BaselineError as error:
                raise BundleError(str(error)) from error

        px4_after = collect_git_provenance(px4_dir)
        assets_after = collect_git_provenance(assets_root)
        source_lock_after = sha256(project_root / SOURCE_LOCK)
        algorithm_tree_after = tree_sha256(project_root / ALGORITHM_TREE)
        try:
            runtime_source_after = (
                validate_runtime_images(project_root, runtime_images_dir) if runtime_before is not None else None
            )
        except BaselineError as error:
            raise BundleError(str(error)) from error
        cache_source_after = optional_plane_build_cache(plane_build_cache, plane_build_cache_reference)
        toolkit_source_after: OfflineToolkitBundle | None = None
        if toolkit_before is not None:
            assert offline_nvidia_toolkit_dir is not None
            try:
                toolkit_source_after = validate_offline_toolkit(offline_nvidia_toolkit_dir)
            except OfflineToolkitError as error:
                raise BundleError(str(error)) from error
        if (
            px4_before != px4_after
            or assets_before != assets_after
            or source_lock_before != source_lock_after
            or algorithm_tree_before != algorithm_tree_after
            or runtime_before != runtime_source_after
            or cache_before != cache_source_after
            or (toolkit_before is not None and toolkit_source_after is not None and toolkit_fingerprint(toolkit_before) != toolkit_fingerprint(toolkit_source_after))
        ):
            raise BundleError("复制期间检测到输入工作树发生变化；请在输入稳定后重试")

        lock_text = render_development_lock(
            project_root,
            px4_dir,
            assets_root,
            px4_before,
            assets_before,
            source_lock_before,
            algorithm_tree_before,
        )
        (staging / "development-lock.ini").write_text(lock_text, encoding="utf-8")
        if runtime_after is not None:
            try:
                baseline_text = render_baseline_manifest(
                    development_lock_sha256=baseline_sha256(staging / "development-lock.ini"),
                    source_lock_sha256=baseline_sha256(project_destination / SOURCE_LOCK),
                    algorithm_tree_sha256=tree_sha256(project_destination / ALGORITHM_TREE),
                    images_config_sha256=baseline_sha256(project_destination / "config" / "images.ini"),
                    runtime_manifest_sha256=baseline_sha256(project_destination / "images" / "manifest.json"),
                    images=runtime_after,
                    cache=cache_after,
                )
            except BaselineError as error:
                raise BundleError(str(error)) from error
            (staging / BASELINE_MANIFEST_NAME).write_text(baseline_text, encoding="utf-8")
        staging.replace(output)
    except BaseException:
        shutil.rmtree(staging, ignore_errors=True)
        raise
    print(f"已生成可迁移开发工作区: {output}")
    return output


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-dir", type=Path, required=True, help="实际 PX4-Autopilot 工作树")
    parser.add_argument("--assets-root", type=Path, required=True, help="实际 px4-gazebo-assets 工作树")
    parser.add_argument("--output", type=Path, required=True, help="不存在的开发工作区输出目录")
    parser.add_argument(
        "--runtime-images-dir",
        type=Path,
        help="build_release.py 生成的 images 目录；指定后生成可导入六镜像的开发基线",
    )
    parser.add_argument(
        "--plane-build-cache",
        type=Path,
        help="可选 Docker builder 镜像归档；必须与 --plane-build-cache-reference 一起使用",
    )
    parser.add_argument(
        "--plane-build-cache-reference",
        help="可选 builder 镜像引用；供 build_dev_plane.py 作为 --cache-from 使用",
    )
    parser.add_argument(
        "--offline-nvidia-toolkit-dir",
        type=Path,
        help="prepare_offline_nvidia_toolkit.py 生成的离线包目录；目标机无需联网即可配置 Docker GPU runtime",
    )
    parser.add_argument("--dry-run", action="store_true", help="仅校验输入并显示打包计划，不写入文件")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    create_bundle(
        ROOT,
        args.px4_dir,
        args.assets_root,
        args.output,
        runtime_images_dir=args.runtime_images_dir,
        plane_build_cache=args.plane_build_cache,
        plane_build_cache_reference=args.plane_build_cache_reference,
        offline_nvidia_toolkit_dir=args.offline_nvidia_toolkit_dir,
        dry_run=args.dry_run,
    )
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except BundleError as error:
        print(f"错误: {error}", file=sys.stderr)
        raise SystemExit(2)
