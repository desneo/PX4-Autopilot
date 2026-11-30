#!/usr/bin/env python3
"""在独立 Ubuntu 22.04 算法构建器中生成可热替换的算法产物。"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from algorithm_artifact import (
    ARTIFACT_MANIFEST_NAME,
    AlgorithmArtifactError,
    LIBRARY_NAME,
    contract_hashes,
    render_artifact_manifest,
    sha256_file,
    validate_library,
)


DEFAULT_BUILDER_IMAGE = "midcourse-lab/algorithm-builder:ubuntu22.04"


class BuildError(RuntimeError):
    """外部算法构建前置条件或构建过程不满足时抛出。"""


def positive_jobs(value: str) -> int:
    try:
        jobs = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("jobs 必须是正整数") from error
    if jobs < 1:
        raise argparse.ArgumentTypeError("jobs 必须大于或等于 1")
    return jobs


def require_inputs(algorithm_dir: Path, common_include: Path, output: Path) -> None:
    if not (algorithm_dir / "CMakeLists.txt").is_file():
        raise BuildError(f"算法源码目录不完整，缺少 CMakeLists.txt: {algorithm_dir}")
    for relative in ("algorithm/midcourse_alg.h", "geo_types.h"):
        if not (common_include / relative).is_file():
            raise BuildError(f"公共 ABI 头目录不完整，缺少 {relative}: {common_include}")
    if output.exists():
        raise BuildError(f"输出目录已存在，拒绝覆盖: {output}")


def docker_command(
    docker: str,
    builder_image: str,
    algorithm_dir: Path,
    common_include: Path,
    staging_dir: Path,
    jobs: int,
) -> list[str]:
    script = " && ".join(
        (
            "set -eu",
            "cmake -S /work/algorithm -B /tmp/midcourse-algorithm-build "
            "-DCMAKE_BUILD_TYPE=Release -DMIDCOURSE_BUILD_PYTHON=OFF "
            "-DMIDCOURSE_COMMON_INCLUDE=/work/common_include -DBUILD_TESTING=ON",
            f"cmake --build /tmp/midcourse-algorithm-build --parallel {jobs}",
            "ctest --test-dir /tmp/midcourse-algorithm-build --output-on-failure",
            f"install -m 0755 /tmp/midcourse-algorithm-build/{LIBRARY_NAME} /out/{LIBRARY_NAME}",
        )
    )
    return [
        docker,
        "run",
        "--rm",
        "--network=none",
        "--user",
        f"{os.getuid()}:{os.getgid()}",
        "--mount",
        f"type=bind,src={algorithm_dir},dst=/work/algorithm,readonly",
        "--mount",
        f"type=bind,src={common_include},dst=/work/common_include,readonly",
        "--mount",
        f"type=bind,src={staging_dir},dst=/out",
        builder_image,
        "bash",
        "-lc",
        script,
    ]


def image_exists(docker: str, reference: str) -> bool:
    result = subprocess.run(
        [docker, "image", "inspect", reference],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        check=False,
    )
    return result.returncode == 0


def build_artifact(
    algorithm_dir: Path,
    common_include: Path,
    output: Path,
    *,
    builder_image: str = DEFAULT_BUILDER_IMAGE,
    jobs: int = 2,
) -> Path:
    algorithm_dir = algorithm_dir.expanduser().resolve()
    common_include = common_include.expanduser().resolve()
    output = output.expanduser().resolve()
    require_inputs(algorithm_dir, common_include, output)
    docker = shutil.which("docker")
    if docker is None:
        raise BuildError("未找到 docker；外部构建机必须先导入算法构建器 OCI 归档")
    if not image_exists(docker, builder_image):
        raise BuildError(
            f"未导入算法构建器镜像: {builder_image}；请从 .56 拷贝归档后执行 docker load --input <archive>"
        )

    output.parent.mkdir(parents=True, exist_ok=True)
    staging_dir = Path(tempfile.mkdtemp(prefix=f".{output.name}.building-", dir=output.parent))
    try:
        command = docker_command(docker, builder_image, algorithm_dir, common_include, staging_dir, jobs)
        print("开始在独立 Ubuntu 22.04 构建器中编译算法产物", flush=True)
        print("执行:", " ".join(command), flush=True)
        result = subprocess.run(command, check=False)
        if result.returncode != 0:
            raise BuildError(f"算法构建或 CTest 失败，退出码 {result.returncode}")
        library = staging_dir / LIBRARY_NAME
        soname = validate_library(library)
        hashes = contract_hashes(common_include)
        manifest = render_artifact_manifest(
            library_sha256=sha256_file(library),
            soname=soname,
            hashes=hashes,
            builder_image=builder_image,
        )
        (staging_dir / ARTIFACT_MANIFEST_NAME).write_text(manifest, encoding="utf-8")
        os.replace(staging_dir, output)
    except OSError as error:
        raise BuildError(f"无法写入算法产物目录: {output}: {error}") from error
    finally:
        if staging_dir.exists():
            shutil.rmtree(staging_dir)

    print(f"完成: 已生成算法热替换产物: {output}")
    print(f"完成: 构建时间（UTC）: {datetime.now(timezone.utc).isoformat(timespec='seconds')}")
    print("目标机使用: python3 scripts/install_algorithm_artifact.py --artifact <该目录>")
    return output


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--algorithm-dir", type=Path, required=True, help="仅包含 midcourse_alg 源码的目录")
    parser.add_argument("--common-include", type=Path, required=True, help="权威 common_include 目录")
    parser.add_argument("--output", type=Path, required=True, help="新算法产物目录；必须不存在")
    parser.add_argument("--builder-image", default=DEFAULT_BUILDER_IMAGE, help="已导入的 Ubuntu 22.04 算法构建器镜像")
    parser.add_argument("--jobs", type=positive_jobs, default=2, help="容器内编译并行数，默认 2")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        build_artifact(
            args.algorithm_dir,
            args.common_include,
            args.output,
            builder_image=args.builder_image,
            jobs=args.jobs,
        )
    except (AlgorithmArtifactError, BuildError, OSError) as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
