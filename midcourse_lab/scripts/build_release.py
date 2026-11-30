#!/usr/bin/env python3
"""从当前真实工作树构建可离线部署的 x86_64 OCI 发布包。"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from development_baseline import BaselineError, ImageArchive, validate_runtime_images


ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = ROOT.parent
IMAGE_KEYS = {
    "zenoh_router": "midcourse-lab/zenoh-router",
    "simulator": "midcourse-lab/simulator",
    "radar_bridge": "midcourse-lab/radar-bridge",
    "plane": "midcourse-lab/plane",
    "control_api": "midcourse-lab/control-api",
    "console_web": "midcourse-lab/console-web",
}
ZENOH_VERSION = "1.10.0"
ZENOH_ARCHIVE_URL = (
    f"https://github.com/eclipse-zenoh/zenoh/releases/download/{ZENOH_VERSION}/"
    f"zenoh-{ZENOH_VERSION}-x86_64-unknown-linux-gnu-debian.zip"
)
ZENOH_ARCHIVE_SHA256 = "0025546d81164a2c0747642e28f031bd237289d0c1bdb1ccc0d262c06376ecf5"


def fail(message: str) -> None:
    raise RuntimeError(message)


def run(command: list[str], *, cwd: Path | None = None) -> None:
    print("执行:", " ".join(command), flush=True)
    result = subprocess.run(command, cwd=cwd, check=False)
    if result.returncode != 0:
        fail(f"命令失败，退出码 {result.returncode}: {' '.join(command)}")


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def positive_jobs(value: str) -> int:
    try:
        jobs = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("jobs 必须是正整数") from error
    if jobs < 1:
        raise argparse.ArgumentTypeError("jobs 必须大于或等于 1")
    return jobs


def ignore_source(directory: str, names: list[str]) -> set[str]:
    ignored = {".git", "build", "logs", ".cache", "__pycache__", ".pytest_cache"}
    return ignored.intersection(names)


def ignore_px4_source(directory: str, names: list[str]) -> set[str]:
    return ignore_source(directory, names).union({"midcourse_lab"}.intersection(names))


def copy_simulator_context(px4_dir: Path, assets_root: Path, version: str) -> Path:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    context = ROOT / ".release-context" / f"{version}-{stamp}"
    if context.exists():
        fail(f"发布上下文已存在: {context}")
    context.parent.mkdir(parents=True, exist_ok=True)
    print(f"复制真实 PX4 与资产快照到构建上下文: {context}", flush=True)
    shutil.copytree(px4_dir, context / "px4", ignore=ignore_px4_source, symlinks=True)
    shutil.copytree(assets_root, context / "assets", ignore=ignore_source, symlinks=True)
    (context / "lab" / "services").mkdir(parents=True)
    shutil.copytree(ROOT / "services" / "simulator", context / "lab" / "services" / "simulator", symlinks=True)
    return context


def prepare_zenoh_context(release_context: Path) -> Path:
    """通过宿主机网络下载并校验 Zenoh 归档，避免依赖构建容器网络。"""
    curl = shutil.which("curl")
    if curl is None:
        fail("未找到 curl，无法下载 Zenoh Router 构建归档")
    context = release_context / "lab" / "services" / "zenoh_router"
    context.mkdir(parents=True)
    shutil.copy2(ROOT / "services" / "zenoh_router" / "Dockerfile", context / "Dockerfile")
    archive = context / "zenoh.zip"
    print("下载并校验 Zenoh Router 构建归档…", flush=True)
    run(
        [
            curl,
            "--fail",
            "--location",
            "--retry",
            "5",
            "--retry-all-errors",
            "--connect-timeout",
            "20",
            "--speed-limit",
            "1024",
            "--speed-time",
            "60",
            "--output",
            str(archive),
            ZENOH_ARCHIVE_URL,
        ]
    )
    actual_sha256 = sha256(archive)
    if actual_sha256 != ZENOH_ARCHIVE_SHA256:
        fail(f"Zenoh Router 归档校验失败: 预期 {ZENOH_ARCHIVE_SHA256}，实际 {actual_sha256}")
    return context


def write_image_config(references: dict[str, str]) -> None:
    lines = [
        "; 发布镜像引用。由 scripts/build_release.py 生成；部署端 labctl 会原样使用。",
        "[images]",
    ]
    lines.extend(f"{key} = {references[key]}" for key in IMAGE_KEYS)
    (ROOT / "config" / "images.ini").write_text("\n".join(lines) + "\n", encoding="utf-8")


def plane_build_cache_reference(tag: str) -> str:
    """开发基线专用 builder 镜像引用；不属于六个运行服务。"""
    return f"midcourse-lab/plane-builder-cache:{tag}"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--px4-dir", type=Path, default=WORKSPACE_ROOT, help="实际 PX4-Autopilot 工作树")
    parser.add_argument("--assets-root", type=Path, default=WORKSPACE_ROOT.parent / "px4-gazebo-assets", help="实际 Gazebo 资产工作树")
    parser.add_argument("--version", default=datetime.now(timezone.utc).strftime("%Y%m%d"), help="发布 tag 后缀")
    parser.add_argument("--jobs", type=positive_jobs, default=2, help="镜像内编译并行数，默认 2")
    parser.add_argument(
        "--reuse-current-image",
        action="append",
        choices=tuple(IMAGE_KEYS),
        default=[],
        metavar="SERVICE",
        help=(
            "复用当前 images/manifest.json 中已校验的服务镜像；可重复指定。"
            "复用服务保留原镜像引用和 OCI 归档，只构建未指定的服务。"
        ),
    )
    parser.add_argument(
        "--export-plane-build-cache",
        action="store_true",
        help="额外导出开发基线可选的 plane builder 缓存；不会写入运行镜像清单",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if platform.machine().lower() not in {"x86_64", "amd64"}:
        fail("只能在 x86_64 构建机创建发布镜像")
    docker = shutil.which("docker")
    if docker is None:
        fail("未找到 docker")
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,63}", args.version):
        fail("version 只能包含字母、数字、点、下划线和连字符")
    reused_keys = set(args.reuse_current_image)
    reused_images: dict[str, ImageArchive] = {}
    if reused_keys:
        try:
            reused_images = {image.key: image for image in validate_runtime_images(ROOT)}
        except BaselineError as error:
            fail(f"无法复用当前运行镜像: {error}")
        if set(reused_images) != set(IMAGE_KEYS):
            fail("当前运行镜像清单不完整，不能执行增量发布")
    px4_dir = args.px4_dir.resolve()
    assets_root = args.assets_root.resolve()
    for path, marker in ((px4_dir, "scenarios/02_rocket_two_axis_pod/start.sh"), (assets_root, "worlds")):
        if not (path / marker).exists():
            fail(f"不是所需的实际源码目录: {path}")

    tag = f"release-{args.version}"
    references = {key: f"{repository}:{tag}" for key, repository in IMAGE_KEYS.items()}
    for key in reused_keys:
        references[key] = reused_images[key].reference
    if reused_keys:
        print(f"复用当前已校验发布镜像: {', '.join(sorted(reused_keys))}", flush=True)

    simulator_context: Path | None = None
    zenoh_context: Path | None = None
    if {"simulator", "zenoh_router"}.difference(reused_keys):
        simulator_context = copy_simulator_context(px4_dir, assets_root, args.version)
    if "zenoh_router" not in reused_keys:
        assert simulator_context is not None
        zenoh_context = prepare_zenoh_context(simulator_context)
    build_jobs = ["--build-arg", f"BUILD_JOBS={args.jobs}"]
    if "plane" not in reused_keys:
        run([docker, "build", *build_jobs, "--target", "plane", "--tag", references["plane"], "--file", "services/flight/Dockerfile", "."], cwd=ROOT)
    if "radar_bridge" not in reused_keys:
        run([docker, "build", *build_jobs, "--target", "radar-bridge", "--tag", references["radar_bridge"], "--file", "services/flight/Dockerfile", "."], cwd=ROOT)
    if "zenoh_router" not in reused_keys:
        assert zenoh_context is not None
        run([docker, "build", "--tag", references["zenoh_router"], "--file", str(zenoh_context / "Dockerfile"), str(zenoh_context)], cwd=ROOT)
    if "control_api" not in reused_keys:
        run([docker, "build", "--build-arg", f"RADAR_BRIDGE_IMAGE={references['radar_bridge']}", "--tag", references["control_api"], "--file", "services/control_api/Dockerfile", "services/control_api"], cwd=ROOT)
    if "console_web" not in reused_keys:
        run([docker, "build", "--tag", references["console_web"], "--file", "services/console_web/Dockerfile", "services/console_web"], cwd=ROOT)
    if "simulator" not in reused_keys:
        assert simulator_context is not None
        run([docker, "build", *build_jobs, "--tag", references["simulator"], "--file", str(ROOT / "services" / "simulator" / "Dockerfile"), str(simulator_context)])

    images_dir = ROOT / "images"
    images_dir.mkdir(exist_ok=True)
    entries: list[dict[str, str]] = []
    for key, reference in references.items():
        if key in reused_keys:
            reused = reused_images[key]
            entries.append({"archive": reused.relative_archive, "sha256": reused.sha256, "reference": reused.reference})
            continue
        archive = images_dir / f"{key}-{tag}.tar"
        if archive.exists():
            fail(f"拒绝覆盖已有发布归档: {archive}")
        run([docker, "image", "inspect", reference])
        run([docker, "save", "--output", str(archive), reference])
        entries.append({"archive": str(archive.relative_to(ROOT)), "sha256": sha256(archive), "reference": reference})
    manifest = {"version": args.version, "created_at": datetime.now(timezone.utc).isoformat(), "images": entries}
    (images_dir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    write_image_config(references)
    if args.export_plane_build_cache:
        cache_reference = plane_build_cache_reference(tag)
        cache_archive = images_dir / f"plane-build-cache-{tag}.tar"
        if cache_archive.exists():
            fail(f"拒绝覆盖已有 plane 构建缓存归档: {cache_archive}")
        # 此构建与上面的 plane/radar-bridge 共用 Docker 层缓存；内联元数据同时兼容 BuildKit。
        # 导出的镜像只供开发机 --cache-from 使用，不属于六个运行服务。
        run(
            [
                docker,
                "build",
                *build_jobs,
                "--build-arg",
                "BUILDKIT_INLINE_CACHE=1",
                "--target",
                "builder",
                "--tag",
                cache_reference,
                "--file",
                "services/flight/Dockerfile",
                ".",
            ],
            cwd=ROOT,
        )
        run([docker, "image", "inspect", cache_reference])
        run([docker, "save", "--output", str(cache_archive), cache_reference])
        print(f"开发基线 plane 构建缓存已生成: {cache_archive}")
        print(f"开发基线缓存镜像引用: {cache_reference}")
    print(f"发布镜像已生成: {images_dir / 'manifest.json'}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except RuntimeError as error:
        print(f"错误: {error}", file=sys.stderr)
        raise SystemExit(2)
