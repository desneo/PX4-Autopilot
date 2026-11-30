#!/usr/bin/env python3
"""在构建机预制并导出离线算法构建器 OCI 归档。"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys
import uuid

from build_algorithm_artifact import DEFAULT_BUILDER_IMAGE, positive_jobs


ROOT = Path(__file__).resolve().parents[1]


class PrepareError(RuntimeError):
    """算法构建器预制失败时抛出。"""


def run(command: list[str], *, cwd: Path | None = None) -> None:
    print("执行:", " ".join(command), flush=True)
    result = subprocess.run(command, cwd=cwd, check=False)
    if result.returncode != 0:
        raise PrepareError(f"命令失败，退出码 {result.returncode}: {' '.join(command)}")


def prepare_builder(output: Path, *, image: str = DEFAULT_BUILDER_IMAGE, jobs: int = 2) -> Path:
    output = output.expanduser().resolve()
    if output.exists():
        raise PrepareError(f"输出归档已存在，拒绝覆盖: {output}")
    docker = shutil.which("docker")
    if docker is None:
        raise PrepareError("未找到 docker")
    output.parent.mkdir(parents=True, exist_ok=True)
    run(
        [
            docker,
            "build",
            "--build-arg",
            f"BUILD_JOBS={jobs}",
            "--target",
            "algorithm-builder",
            "--tag",
            image,
            "--file",
            "services/flight/Dockerfile",
            ".",
        ],
        cwd=ROOT,
    )
    temporary = output.with_name(f".{output.name}.{uuid.uuid4().hex}.tmp")
    try:
        run([docker, "image", "save", "--output", str(temporary), image])
        if not temporary.is_file() or temporary.stat().st_size == 0:
            raise PrepareError("Docker 未生成算法构建器 OCI 归档")
        os.replace(temporary, output)
    finally:
        if temporary.exists():
            temporary.unlink()
    print(f"完成: 已导出算法构建器 OCI 归档: {output}")
    print(f"完成: 外部构建机导入: docker load --input {output.name}")
    return output


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="输出 OCI tar；必须不存在")
    parser.add_argument("--image", default=DEFAULT_BUILDER_IMAGE, help="导出的构建器镜像引用")
    parser.add_argument("--jobs", type=positive_jobs, default=2, help="Docker 构建并行参数，默认 2")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        prepare_builder(args.output, image=args.image, jobs=args.jobs)
    except (PrepareError, OSError) as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
