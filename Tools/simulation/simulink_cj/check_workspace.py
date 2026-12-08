"""只读核查 PX4 与 Gazebo 资产仓均处于 simulink-sim 分支。"""
from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys

REQUIRED_BRANCH = 'simulink-sim'
DEFAULT_PX4_ROOT = Path(__file__).resolve().parents[3]


def _git(root: Path, *args: str) -> str:
    """以参数数组执行只读 Git 命令，兼容普通仓库与 worktree。"""
    try:
        result = subprocess.run(
            ['git', '-C', str(root), *args],
            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            check=False,
        )
    except OSError as error:
        raise RuntimeError(f'无法运行 Git：{error}') from error
    if result.returncode:
        detail = result.stderr.strip() or result.stdout.strip()
        raise RuntimeError(f'Git 检查失败：{root}：{detail}')
    return result.stdout.strip()


def _repository(root: Path, label: str) -> dict:
    if not root.is_dir():
        raise RuntimeError(f'{label} 仓库目录不存在：{root}')
    actual_root = Path(_git(root, 'rev-parse', '--show-toplevel')).resolve()
    if actual_root != root:
        raise RuntimeError(f'{label} 路径不是仓库根目录：{root}；实际根目录：{actual_root}')
    branch = _git(root, 'branch', '--show-current')
    if branch != REQUIRED_BRANCH:
        current = branch or 'detached HEAD（分离状态）'
        raise RuntimeError(
            f'{label} 必须处于 {REQUIRED_BRANCH} 分支，当前为 {current}：{root}'
        )
    return {'root': root, 'branch': branch,
            'head': _git(root, 'rev-parse', '--verify', 'HEAD'),
            'tree': _git(root, 'rev-parse', '--verify', 'HEAD^{tree}')}


def assert_workspace(px4_root: str | Path | None = None,
                     assets_root: str | Path | None = None) -> dict:
    """返回两个仓库的 root/branch/head/tree，失败抛出 RuntimeError。

    默认使用本文件所在 PX4 仓库及其相邻 px4-gazebo-assets；允许开发期
    工作区有修改。只查询 Git，不 fetch、pull、切换分支或修改文件。
    """
    px4 = Path(px4_root if px4_root is not None else DEFAULT_PX4_ROOT).resolve()
    assets = Path(assets_root if assets_root is not None
                  else px4.parent / 'px4-gazebo-assets').resolve()
    if px4 == assets:
        raise RuntimeError('PX4 与 Gazebo 资产必须指定两个不同的仓库根目录')
    return {'px4': _repository(px4, 'PX4'),
            'assets': _repository(assets, 'Gazebo 资产')}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--px4-root', type=Path, help='PX4 仓库根目录')
    parser.add_argument('--assets-root', type=Path, help='Gazebo 资产仓库根目录')
    args = parser.parse_args(argv)
    try:
        workspace = assert_workspace(args.px4_root, args.assets_root)
    except RuntimeError as error:
        print(f'工作区检查失败：{error}', file=sys.stderr)
        return 1
    for key, label in [('px4', 'PX4'), ('assets', 'Gazebo 资产')]:
        info = workspace[key]
        print(f'{label}：{info["root"]}（{info["branch"]}）')
        print(f'  HEAD {info["head"]}')
        print(f'  tree {info["tree"]}')
    print('工作区检查通过；允许存在未提交修改。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
