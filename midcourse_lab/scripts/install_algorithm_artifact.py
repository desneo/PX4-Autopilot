#!/usr/bin/env python3
"""校验并原子安装外部构建的中制导算法热替换产物。"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import uuid

from algorithm_artifact import (
    ARTIFACT_MANIFEST_NAME,
    PLANE_ABI_MANIFEST_NAME,
    AlgorithmArtifact,
    AlgorithmArtifactError,
    read_artifact,
    read_plane_abi_manifest_text,
)
import labctl


ROOT = Path(__file__).resolve().parents[1]
OVERLAY_DIR = ROOT / "runtime" / "algorithm"
ACTIVE_TASK_STATES = frozenset({"preparing", "running"})


class InstallError(RuntimeError):
    """目标机不能安全应用算法覆盖层时抛出。"""


def require_docker() -> str:
    docker = shutil.which("docker")
    if docker is None:
        raise InstallError("未找到 docker；目标机必须先导入并启动开发基线")
    return docker


def plane_image_reference() -> str:
    try:
        return labctl.read_image_references(ROOT / "config" / "images.ini")["PLANE_IMAGE"]
    except labctl.LabError as error:
        raise InstallError(str(error)) from error


def image_exists(docker: str, reference: str) -> None:
    result = subprocess.run([docker, "image", "inspect", reference], capture_output=True, text=True, check=False)
    if result.returncode != 0:
        raise InstallError(f"当前 plane 镜像尚未导入: {reference}")


def plane_contract_hashes(docker: str, reference: str) -> dict[str, str]:
    result = subprocess.run(
        [docker, "run", "--rm", "--entrypoint", "/bin/cat", reference, f"/opt/plane/{PLANE_ABI_MANIFEST_NAME}"],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip()
        raise InstallError(
            f"plane 镜像未携带 {PLANE_ABI_MANIFEST_NAME}，不能使用算法热替换；"
            f"请先导入包含该能力的新基线镜像{': ' + detail if detail else ''}"
        )
    try:
        return read_plane_abi_manifest_text(result.stdout)
    except AlgorithmArtifactError as error:
        raise InstallError(f"plane 镜像 ABI 清单无效: {error}") from error


def ensure_contract_matches(artifact: AlgorithmArtifact, expected_hashes: dict[str, str]) -> None:
    mismatches = sorted(key for key, value in expected_hashes.items() if artifact.contract_hashes.get(key) != value)
    if mismatches:
        raise InstallError(f"算法产物与当前 plane 公共 ABI 不兼容: {', '.join(mismatches)}")


def ensure_mission_inactive(*, force: bool) -> None:
    mission_path = ROOT / "runtime" / "mission.json"
    if not mission_path.exists():
        return
    try:
        value = json.loads(mission_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as error:
        raise InstallError(f"无法确认当前任务状态: {mission_path}: {error}") from error
    state = value.get("state") if isinstance(value, dict) else None
    if state in ACTIVE_TASK_STATES and not force:
        raise InstallError(
            f"当前中制导任务处于 {state}，拒绝重启 plane；请先停止任务，或确认风险后传入 --force"
        )


def check_dynamic_linking(docker: str, reference: str, artifact_root: Path) -> None:
    """在实际 Ubuntu 22.04 plane 镜像中验证覆盖路径和全部动态依赖。"""
    command = [
        docker,
        "run",
        "--rm",
        "--network=none",
        "--mount",
        f"type=bind,src={artifact_root},dst=/opt/plane/algorithm-overlay,readonly",
        "--entrypoint",
        "/bin/sh",
        reference,
        "-lc",
        "LD_LIBRARY_PATH=/opt/plane/algorithm-overlay ldd /opt/plane/plane",
    ]
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip()
        raise InstallError(f"算法产物无法在当前 plane 镜像中完成动态链接: {detail}")
    if "not found" in result.stdout:
        raise InstallError(f"算法产物缺少运行时动态依赖: {result.stdout.strip()}")
    expected_path = "/opt/plane/algorithm-overlay/libmidcourse_alg.so"
    if expected_path not in result.stdout:
        raise InstallError("动态链接检查未使用算法覆盖库，拒绝安装")


def overlay_directory() -> Path:
    runtime_dir = ROOT / "runtime"
    runtime_dir.mkdir(parents=True, exist_ok=True)
    if OVERLAY_DIR.exists() and (not OVERLAY_DIR.is_dir() or OVERLAY_DIR.is_symlink()):
        raise InstallError(f"算法覆盖路径必须是普通目录: {OVERLAY_DIR}")
    OVERLAY_DIR.mkdir(mode=0o755, exist_ok=True)
    return OVERLAY_DIR


def atomic_copy(source: Path, destination: Path) -> None:
    temporary = destination.with_name(f".{destination.name}.{uuid.uuid4().hex}.tmp")
    try:
        shutil.copyfile(source, temporary)
        os.chmod(temporary, 0o644)
        with temporary.open("rb") as stream:
            os.fsync(stream.fileno())
        os.replace(temporary, destination)
    finally:
        if temporary.exists():
            temporary.unlink()


def snapshot_overlay(directory: Path) -> Path:
    snapshot = Path(tempfile.mkdtemp(prefix=".algorithm-rollback-", dir=directory.parent))
    for filename in ("libmidcourse_alg.so", ARTIFACT_MANIFEST_NAME):
        source = directory / filename
        if source.is_file():
            shutil.copy2(source, snapshot / filename)
    return snapshot


def restore_overlay(directory: Path, snapshot: Path) -> None:
    for filename in ("libmidcourse_alg.so", ARTIFACT_MANIFEST_NAME):
        source = snapshot / filename
        destination = directory / filename
        if source.is_file():
            atomic_copy(source, destination)
        elif destination.exists():
            destination.unlink()


def plane_is_running(docker: str) -> bool:
    result = subprocess.run(
        [
            docker,
            "ps",
            "--quiet",
            "--filter",
            "label=com.docker.compose.project=midcourse-lab",
            "--filter",
            "label=com.docker.compose.service=plane-uav1",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        raise InstallError("无法查询当前 plane 容器状态")
    return bool(result.stdout.strip())


def restart_plane() -> None:
    try:
        labctl.compose(["up", "--detach", "--no-deps", "--force-recreate", "plane-uav1"])
    except labctl.LabError as error:
        raise InstallError(f"plane 重启失败: {error}") from error


def apply_artifact(artifact_root: Path, *, force: bool = False) -> None:
    ensure_mission_inactive(force=force)
    artifact = read_artifact(artifact_root)
    docker = require_docker()
    reference = plane_image_reference()
    image_exists(docker, reference)
    expected_hashes = plane_contract_hashes(docker, reference)
    ensure_contract_matches(artifact, expected_hashes)
    check_dynamic_linking(docker, reference, artifact.root)
    directory = overlay_directory()
    snapshot = snapshot_overlay(directory)
    was_running = plane_is_running(docker)
    try:
        atomic_copy(artifact.library, directory / artifact.library.name)
        atomic_copy(artifact.root / ARTIFACT_MANIFEST_NAME, directory / ARTIFACT_MANIFEST_NAME)
        if was_running:
            restart_plane()
    except (InstallError, OSError) as error:
        restore_overlay(directory, snapshot)
        if was_running:
            try:
                restart_plane()
            except InstallError:
                pass
        raise InstallError(f"算法更新未生效，已回滚覆盖层: {error}") from error
    finally:
        shutil.rmtree(snapshot, ignore_errors=True)
    if was_running:
        print("完成: 算法覆盖库已原子安装，plane-uav1 已强制重建并加载新库")
    else:
        print("完成: 算法覆盖库已原子安装；plane-uav1 未运行，将在下次 labctl.py up 时加载")


def remove_artifact(*, force: bool = False) -> None:
    ensure_mission_inactive(force=force)
    docker = require_docker()
    directory = overlay_directory()
    snapshot = snapshot_overlay(directory)
    was_running = plane_is_running(docker)
    try:
        for filename in ("libmidcourse_alg.so", ARTIFACT_MANIFEST_NAME):
            path = directory / filename
            if path.exists():
                path.unlink()
        if was_running:
            restart_plane()
    except (InstallError, OSError) as error:
        restore_overlay(directory, snapshot)
        if was_running:
            try:
                restart_plane()
            except InstallError:
                pass
        raise InstallError(f"算法覆盖层移除失败，已回滚: {error}") from error
    finally:
        shutil.rmtree(snapshot, ignore_errors=True)
    if was_running:
        print("完成: 已移除算法覆盖库，plane-uav1 已重建并回退到镜像内基线算法")
    else:
        print("完成: 已移除算法覆盖库；下次 labctl.py up 将使用镜像内基线算法")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--artifact", type=Path, help="外部构建的算法产物目录")
    action.add_argument("--remove", action="store_true", help="移除覆盖库并回退到 plane 镜像内算法")
    parser.add_argument("--force", action="store_true", help="任务处于 preparing/running 时仍允许重启 plane")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        if args.remove:
            remove_artifact(force=args.force)
        else:
            assert args.artifact is not None
            apply_artifact(args.artifact, force=args.force)
    except (AlgorithmArtifactError, InstallError, OSError) as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
