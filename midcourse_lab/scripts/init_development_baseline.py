#!/usr/bin/env python3
"""校验、导入并初始化可迁移的中制导开发基线。"""

from __future__ import annotations

import argparse
import configparser
from pathlib import Path
import shutil
import subprocess
import sys

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from development_baseline import BaselineDescription, BaselineError, validate_baseline
from configure_development_git import (
    DevelopmentGitError,
    configure_repositories,
    load_repository_specs,
    require_repository_layout,
)
from package_development_workspace import tree_sha256


ROOT = Path(__file__).resolve().parents[1]


def run(command: list[str]) -> None:
    print("执行:", " ".join(command), flush=True)
    result = subprocess.run(command, check=False)
    if result.returncode != 0:
        raise BaselineError(f"命令失败，退出码 {result.returncode}: {' '.join(command)}")


def verify_pristine_algorithm_source(description: BaselineDescription) -> None:
    """按基线创建时的内容校验算法树；用于导入前或排障，不适用于日常改算法后。"""
    parser = configparser.ConfigParser(interpolation=None)
    lock = description.root / "development-baseline.ini"
    try:
        parser.read_string(lock.read_text(encoding="utf-8"))
    except (OSError, configparser.Error) as error:
        raise BaselineError(f"开发基线清单无法读取: {lock}: {error}") from error
    expected = parser.get("workspace", "algorithm_tree_sha256", fallback="")
    actual = tree_sha256(description.project_root / "sources/algorithm/midcourse_alg")
    if actual != expected:
        raise BaselineError("算法源码树已偏离开发基线；这是迭代后的正常现象，但不能再视为原始基线")


def import_images(description: BaselineDescription, docker: str) -> None:
    """仅在所有清单校验通过后导入；缓存先导入，运行镜像随后逐份核验。"""
    imports = []
    if description.cache is not None:
        imports.append((description.cache.archive, description.cache.reference, "plane 构建缓存"))
    imports.extend((image.archive, image.reference, f"运行镜像 {image.key}") for image in description.images)
    for archive, reference, label in imports:
        print(f"导入 {label}: {archive.name}", flush=True)
        run([docker, "load", "--input", str(archive)])
        run([docker, "image", "inspect", reference])


def ensure_nvidia_runtime(description: BaselineDescription, docker: str) -> None:
    """有随包 Toolkit 时，要求先离线完成 Docker GPU runtime 配置。"""
    if description.offline_nvidia_toolkit is None:
        return
    result = subprocess.run(
        [docker, "info", "--format", "{{json .Runtimes}}"],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0 or '"nvidia"' not in result.stdout:
        installer = description.project_root / "scripts" / "install_offline_nvidia_toolkit.py"
        raise BaselineError(
            "开发基线携带 NVIDIA Container Toolkit 离线包，但 Docker 尚未注册 nvidia runtime；"
            f"请先执行 sudo {sys.executable} {installer} --bundle-root {description.root}"
        )


def initialize_workspace(description: BaselineDescription) -> None:
    labctl = description.project_root / "scripts/labctl.py"
    if not labctl.is_file():
        raise BaselineError(f"开发工作区缺少初始化工具: {labctl}")
    run([sys.executable, str(labctl), "init"])


def validate_development_repositories(description: BaselineDescription) -> None:
    config = description.project_root / "config" / "development-sources.ini"
    try:
        specs = load_repository_specs(config, root=description.project_root)
        require_repository_layout(specs)
    except DevelopmentGitError as error:
        raise BaselineError(str(error)) from error


def configure_development_repositories(description: BaselineDescription) -> None:
    config = description.project_root / "config" / "development-sources.ini"
    try:
        configure_repositories(config_path=config, root=description.project_root)
    except DevelopmentGitError as error:
        raise BaselineError(str(error)) from error


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--baseline-root",
        type=Path,
        default=ROOT.parent,
        help="开发基线根目录；默认是当前 midcourse_lab 的父目录",
    )
    parser.add_argument("--verify-only", action="store_true", help="只校验清单和归档，不调用 Docker 或初始化")
    parser.add_argument(
        "--verify-pristine-algorithm",
        action="store_true",
        help="额外校验算法树仍与打包时一致；算法迭代后预期会失败",
    )
    parser.add_argument("--no-init", action="store_true", help="导入镜像后不执行 labctl.py init")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        description = validate_baseline(args.baseline_root)
        print(f"通过: 开发基线清单与 {len(description.images)} 个运行镜像归档校验完成")
        validate_development_repositories(description)
        print("通过: midcourse_alg、onboard、common 的 Git 元数据完整")
        if args.verify_pristine_algorithm:
            verify_pristine_algorithm_source(description)
            print("通过: 算法源码树与开发基线一致")
        if args.verify_only:
            return 0
        configure_development_repositories(description)
        print("完成: 三个 plane 源码仓库的更新源已配置")
        docker = shutil.which("docker")
        if docker is None:
            raise BaselineError("未找到 docker；请先安装 Docker Engine 与 Compose v2")
        ensure_nvidia_runtime(description, docker)
        import_images(description, docker)
        if not args.no_init:
            initialize_workspace(description)
            print("完成: 开发基线已导入并初始化。下一步执行 python3 scripts/labctl.py doctor，然后执行 labctl.py up。")
            print("源码更新: python3 scripts/update_plane_sources.py --repo midcourse_alg")
            print("一键重集成: python3 scripts/reintegrate_plane.py --jobs 2")
        else:
            print("完成: 开发基线镜像已导入；已按 --no-init 跳过开发工作区初始化。")
        return 0
    except BaselineError as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
