#!/usr/bin/env python3
"""从构建机导出不含 onboard、PX4 与 Gazebo 源码的算法开发 SDK。"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import sys
import tempfile

from algorithm_artifact import sha256_file
from build_algorithm_artifact import DEFAULT_BUILDER_IMAGE


ROOT = Path(__file__).resolve().parents[1]
ALGORITHM_SOURCE = ROOT / "sources" / "algorithm" / "midcourse_alg"
COMMON_INCLUDE = ROOT / "sources" / "common" / "common_include"
SDK_BUILD_SCRIPTS = ("algorithm_artifact.py", "build_algorithm_artifact.py")
EXCLUDED_DIRECTORIES = frozenset({".git", "build", "__pycache__", ".pytest_cache", ".venv", "venv"})


class SdkError(RuntimeError):
    """算法 SDK 打包输入或输出不满足要求时抛出。"""


def ignore_generated(_: str, names: list[str]) -> set[str]:
    return {name for name in names if name in EXCLUDED_DIRECTORIES}


def render_manifest(builder_archive: Path, builder_image: str) -> str:
    return "\n".join(
        [
            "; 算法 SDK 只包含中制导算法源码、公共 ABI 头与离线 Ubuntu 22.04 构建器。",
            "[sdk]",
            "format = 1",
            "algorithm_source = sources/algorithm/midcourse_alg",
            "common_include = sources/common/common_include",
            "",
            "[builder]",
            f"image = {builder_image}",
            f"archive = images/{builder_archive.name}",
            f"archive_sha256 = {sha256_file(builder_archive)}",
            "",
        ]
    )


def render_readme(builder_archive: Path) -> str:
    return "\n".join(
        [
            "# 中制导算法外部构建 SDK",
            "",
            "此 SDK 不包含 `onboard`、PX4、Gazebo 资产或运行镜像。它只用于生成可部署的",
            "`libmidcourse_alg.so` 热替换产物；目标机不在此 SDK 中编译代码。",
            "",
            "## 外部构建机使用方法",
            "",
            "```bash",
            f"docker load --input images/{builder_archive.name}",
            "# 修改 sources/algorithm/midcourse_alg/ 后执行：",
            "python3 scripts/build_algorithm_artifact.py \\",
            "  --algorithm-dir sources/algorithm/midcourse_alg \\",
            "  --common-include sources/common/common_include \\",
            "  --output output/algorithm-update-001",
            "```",
            "",
            "构建容器固定为 Ubuntu 22.04，构建时禁用网络并执行算法 CTest。将生成的",
            "`output/algorithm-update-001/` 整个目录传给目标机，再由目标工作区的",
            "`scripts/install_algorithm_artifact.py` 安装。",
            "",
        ]
    )


def package_sdk(builder_archive: Path, output: Path, *, builder_image: str = DEFAULT_BUILDER_IMAGE) -> Path:
    builder_archive = builder_archive.expanduser().resolve()
    output = output.expanduser().resolve()
    if not ALGORITHM_SOURCE.is_dir() or not (ALGORITHM_SOURCE / "CMakeLists.txt").is_file():
        raise SdkError(f"算法源码输入不完整: {ALGORITHM_SOURCE}")
    if not (COMMON_INCLUDE / "algorithm" / "midcourse_alg.h").is_file() or not (COMMON_INCLUDE / "geo_types.h").is_file():
        raise SdkError(f"公共 ABI 头输入不完整: {COMMON_INCLUDE}")
    if not builder_archive.is_file() or builder_archive.stat().st_size == 0:
        raise SdkError(f"算法构建器 OCI 归档不存在或为空: {builder_archive}")
    if output.exists():
        raise SdkError(f"输出目录已存在，拒绝覆盖: {output}")

    output.parent.mkdir(parents=True, exist_ok=True)
    staging = Path(tempfile.mkdtemp(prefix=f".{output.name}.building-", dir=output.parent))
    try:
        shutil.copytree(ALGORITHM_SOURCE, staging / "sources" / "algorithm" / "midcourse_alg", ignore=ignore_generated)
        shutil.copytree(COMMON_INCLUDE, staging / "sources" / "common" / "common_include", ignore=ignore_generated)
        scripts_dir = staging / "scripts"
        scripts_dir.mkdir()
        for filename in SDK_BUILD_SCRIPTS:
            shutil.copy2(ROOT / "scripts" / filename, scripts_dir / filename)
        images_dir = staging / "images"
        images_dir.mkdir()
        shutil.copy2(builder_archive, images_dir / builder_archive.name)
        (staging / "sdk.ini").write_text(render_manifest(builder_archive, builder_image), encoding="utf-8")
        (staging / "README.md").write_text(render_readme(builder_archive), encoding="utf-8")
        os.replace(staging, output)
    except OSError as error:
        raise SdkError(f"无法写入算法 SDK: {output}: {error}") from error
    finally:
        if staging.exists():
            shutil.rmtree(staging)
    print(f"完成: 已生成独立算法 SDK: {output}")
    print("完成: SDK 未包含 onboard、PX4、Gazebo 资产或目标机运行镜像")
    return output


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--builder-archive", type=Path, required=True, help="prepare_algorithm_builder.py 导出的 OCI tar")
    parser.add_argument("--output", type=Path, required=True, help="SDK 输出目录；必须不存在")
    parser.add_argument("--builder-image", default=DEFAULT_BUILDER_IMAGE, help="归档内的构建器镜像引用")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        package_sdk(args.builder_archive, args.output, builder_image=args.builder_image)
    except (SdkError, OSError) as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
