#!/usr/bin/env python3
"""从约定的 Git 更新源拉取 plane 的算法、机载或公共源码。"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

SCRIPTS_DIR = Path(__file__).resolve().parent
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from configure_development_git import (
    DEFAULT_CONFIG,
    DevelopmentGitError,
    ROOT,
    RepositorySpec,
    configure_repository,
    current_branch,
    git_output,
    load_repository_specs,
    require_repository_layout,
    run_git,
)


def ensure_clean(spec: RepositorySpec) -> None:
    changed = git_output(spec, "status", "--porcelain=v1", "--untracked-files=all")
    if changed:
        raise DevelopmentGitError(
            f"{spec.name}: 工作树存在未提交修改；请先提交或 stash，再执行更新"
        )


def select_specs(specs: tuple[RepositorySpec, ...], selected: str) -> tuple[RepositorySpec, ...]:
    if selected == "all":
        return specs
    return tuple(spec for spec in specs if spec.name == selected)


def update_sources(
    selected: str, *, config_path: Path = DEFAULT_CONFIG, root: Path = ROOT, dry_run: bool = False
) -> None:
    specs = load_repository_specs(config_path, root=root)
    require_repository_layout(specs)
    chosen = select_specs(specs, selected)
    for spec in chosen:
        ensure_clean(spec)
        if current_branch(spec) != spec.branch:
            raise DevelopmentGitError(
                f"{spec.name}: 当前分支不是 {spec.branch}；拒绝在错误分支拉取"
            )

    for spec in chosen:
        before = git_output(spec, "rev-parse", "--short", "HEAD")
        if dry_run:
            print(
                f"演练: {spec.name} ({before}) 将执行 git pull --rebase {spec.remote} {spec.branch}"
            )
            continue
        configure_repository(spec)
        print(f"[{spec.name}] 更新前: {before}", flush=True)
        run_git(spec, "pull", "--rebase", spec.remote, spec.branch)
        after = git_output(spec, "rev-parse", "--short", "HEAD")
        print(f"[{spec.name}] 更新后: {after}", flush=True)
    if not dry_run:
        print("完成: 源码更新完毕。修改或检查代码后，执行 python3 scripts/reintegrate_plane.py")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--repo",
        choices=("midcourse_alg", "onboard", "common", "all"),
        default="all",
        help="要更新的仓库，默认 all",
    )
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="开发源码 INI 配置路径")
    parser.add_argument("--dry-run", action="store_true", help="只检查状态并显示拉取计划")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        update_sources(args.repo, config_path=args.config, dry_run=args.dry_run)
    except DevelopmentGitError as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
