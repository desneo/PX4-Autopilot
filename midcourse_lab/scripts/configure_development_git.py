#!/usr/bin/env python3
"""配置目标开发机上三个 plane 源码仓库的 Git 更新源。"""

from __future__ import annotations

import argparse
import configparser
from dataclasses import dataclass
from pathlib import Path
import shutil
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / "config" / "development-sources.ini"
REPOSITORY_NAMES = ("midcourse_alg", "onboard", "common")


class DevelopmentGitError(RuntimeError):
    """开发源码仓库缺失、状态异常或 Git 命令失败。"""


@dataclass(frozen=True)
class RepositorySpec:
    name: str
    path: Path
    remote: str
    remote_url: str
    branch: str
    upstream_url: str | None


def is_relative_to(path: Path, parent: Path) -> bool:
    try:
        path.relative_to(parent)
    except ValueError:
        return False
    return True


def load_repository_specs(config_path: Path = DEFAULT_CONFIG, *, root: Path = ROOT) -> tuple[RepositorySpec, ...]:
    parser = configparser.ConfigParser(interpolation=None)
    try:
        parser.read_string(config_path.read_text(encoding="utf-8"))
    except (OSError, configparser.Error) as error:
        raise DevelopmentGitError(f"开发源码配置无法读取: {config_path}: {error}") from error

    root = root.resolve()
    specs: list[RepositorySpec] = []
    for name in REPOSITORY_NAMES:
        if not parser.has_section(name):
            raise DevelopmentGitError(f"开发源码配置缺少 [{name}] section")
        relative = Path(parser.get(name, "path", fallback="").strip())
        remote = parser.get(name, "remote", fallback="").strip()
        remote_url = parser.get(name, "remote_url", fallback="").strip()
        branch = parser.get(name, "branch", fallback="").strip()
        upstream_url = parser.get(name, "upstream_url", fallback="").strip() or None
        path = (root / relative).resolve()
        if not relative.as_posix() or relative.is_absolute() or not is_relative_to(path, root):
            raise DevelopmentGitError(f"[{name}].path 必须是 midcourse_lab 内的相对路径")
        if not remote or not remote_url or not branch:
            raise DevelopmentGitError(f"[{name}] 必须配置 remote、remote_url 和 branch")
        for label, value in (("remote", remote), ("remote_url", remote_url), ("branch", branch)):
            if any(character.isspace() for character in value):
                raise DevelopmentGitError(f"[{name}].{label} 不能包含空白")
        specs.append(RepositorySpec(name, path, remote, remote_url, branch, upstream_url))
    return tuple(specs)


def require_repository_layout(specs: tuple[RepositorySpec, ...]) -> None:
    for spec in specs:
        if not spec.path.is_dir():
            raise DevelopmentGitError(f"源码目录不存在: {spec.path}")
        if not (spec.path / ".git").exists():
            raise DevelopmentGitError(
                f"源码仓库缺少 Git 元数据: {spec.path}；请重新同步包含 Git 元数据的开发基线"
            )


def git_output(spec: RepositorySpec, *arguments: str) -> str:
    git = shutil.which("git")
    if git is None:
        raise DevelopmentGitError(
            "未找到 git；请先执行 sudo python3 scripts/install_development_host_dependencies.py"
        )
    result = subprocess.run(
        [git, "-C", str(spec.path), *arguments],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        detail = result.stderr.strip() or result.stdout.strip() or f"退出码 {result.returncode}"
        raise DevelopmentGitError(f"{spec.name}: git {' '.join(arguments)} 失败: {detail}")
    return result.stdout.strip()


def run_git(spec: RepositorySpec, *arguments: str) -> None:
    print(f"[{spec.name}] 执行: git {' '.join(arguments)}", flush=True)
    git_output(spec, *arguments)


def current_branch(spec: RepositorySpec) -> str:
    return git_output(spec, "symbolic-ref", "--quiet", "--short", "HEAD")


def remote_url(spec: RepositorySpec, name: str) -> str | None:
    git = shutil.which("git")
    if git is None:
        raise DevelopmentGitError(
            "未找到 git；请先执行 sudo python3 scripts/install_development_host_dependencies.py"
        )
    result = subprocess.run(
        [git, "-C", str(spec.path), "remote", "get-url", name],
        capture_output=True,
        text=True,
        check=False,
    )
    return result.stdout.strip() if result.returncode == 0 else None


def validate_branch(spec: RepositorySpec) -> None:
    branch = current_branch(spec)
    if branch != spec.branch:
        raise DevelopmentGitError(
            f"{spec.name}: 当前分支为 {branch!r}，要求分支为 {spec.branch!r}；拒绝自动切换"
        )


def configure_remote(spec: RepositorySpec, name: str, url: str) -> None:
    if remote_url(spec, name) is None:
        run_git(spec, "remote", "add", name, url)
    elif remote_url(spec, name) != url:
        run_git(spec, "remote", "set-url", name, url)


def configure_repository(spec: RepositorySpec, *, check: bool = False) -> None:
    validate_branch(spec)
    expected = {spec.remote: spec.remote_url}
    if spec.upstream_url is not None:
        expected["upstream"] = spec.upstream_url
    if check:
        for name, url in expected.items():
            actual = remote_url(spec, name)
            if actual != url:
                raise DevelopmentGitError(
                    f"{spec.name}: remote {name} 为 {actual!r}，期望 {url!r}"
                )
        tracking_remote = git_output(spec, "config", "--get", f"branch.{spec.branch}.remote")
        tracking_merge = git_output(spec, "config", "--get", f"branch.{spec.branch}.merge")
        if tracking_remote != spec.remote or tracking_merge != f"refs/heads/{spec.branch}":
            raise DevelopmentGitError(f"{spec.name}: 分支跟踪配置与开发源码策略不一致")
        print(f"通过: {spec.name} -> {spec.remote_url} ({spec.branch})")
        return

    for name, url in expected.items():
        configure_remote(spec, name, url)
    run_git(spec, "config", f"branch.{spec.branch}.remote", spec.remote)
    run_git(spec, "config", f"branch.{spec.branch}.merge", f"refs/heads/{spec.branch}")
    print(f"完成: {spec.name} -> {spec.remote_url} ({spec.branch})")


def configure_repositories(
    *, config_path: Path = DEFAULT_CONFIG, root: Path = ROOT, check: bool = False
) -> tuple[RepositorySpec, ...]:
    specs = load_repository_specs(config_path, root=root)
    require_repository_layout(specs)
    for spec in specs:
        configure_repository(spec, check=check)
    return specs


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="只检查分支、远程和跟踪配置，不修改仓库")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="开发源码 INI 配置路径")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        configure_repositories(config_path=args.config, check=args.check)
    except DevelopmentGitError as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
