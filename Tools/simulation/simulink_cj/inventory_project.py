"""记录 CJ 集成的完整代码基线、外部文件和子模块版本；不修改被扫描文件。"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess

PX4 = Path(__file__).resolve().parents[3]
ASSETS = PX4.parent / 'px4-gazebo-assets'
EXTERNAL = {
    'CJ': Path('/home/aeroarx/lyh/CJ'),
    'CJ_G2_Results': Path('/home/aeroarx/lyh/CJ_G2_Results'),
    'CJ_G3_Results': Path('/home/aeroarx/lyh/CJ_G3_Results'),
}
OUTPUT = PX4 / 'scenarios/02_rocket_two_axis_pod/docs/simulink-sim'


def git(root: Path, *args: str) -> str:
    return subprocess.check_output(['git', '-C', str(root), *args], text=True)


def write_json(path: Path, value) -> None:
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def repository_inventory(root: Path) -> dict:
    raw = subprocess.check_output(['git', '-C', str(root), 'ls-tree', '-r', '-z', 'HEAD'])
    files = []
    for record in raw.split(b'\0'):
        if not record:
            continue
        metadata, name = record.split(b'\t', 1)
        mode, kind, oid = metadata.decode().split()
        relative = name.decode('utf-8')
        files.append({'path': relative, 'absolute_path': str(root / relative),
                      'mode': mode, 'type': kind, 'git_object': oid})
    return {'root': str(root), 'branch': git(root, 'branch', '--show-current').strip(),
            'head': git(root, 'rev-parse', 'HEAD').strip(),
            'tree': git(root, 'rev-parse', 'HEAD^{tree}').strip(),
            'tracked_count': len(files), 'files': files}


def external_role(root_name: str, relative: Path) -> str:
    parts = relative.parts
    if any(p.startswith('build') or p in ('__pycache__', 'slprj', 'python_deps') for p in parts):
        return '构建缓存或工具依赖；不作为业务源码修改'
    if root_name == 'CJ' and 'CJ_RflySim' in parts:
        return '原工程附带的 RflySim 文件；当前集成不依赖'
    if root_name == 'CJ' and relative.suffix in ('.slxc', '.original'):
        return '模型缓存或备份；不作为当前导出入口'
    if root_name == 'CJ':
        return '原始 CJ 模型、初始化、标定数据或配套资料；保留来源'
    if root_name == 'CJ_G2_Results' and 'wind_code' in parts:
        return '当前带风模型的生成代码；构建输入'
    if root_name == 'CJ_G2_Results' and 'wind_current' in parts:
        return '当前导出模型、总线类型、输入和数值基准'
    if root_name == 'CJ_G2_Results' and any(p in parts for p in ('packaged_code', 'split_code', 'handoff', 'wind_handoff')):
        return '独立验证留存输入；非当前默认生成代码'
    if 'runs' in parts or 'results' in parts:
        return '验证结果与原始证据；保留且不覆盖'
    return '独立验证工具、说明或输入文件'


def external_inventory(name: str, root: Path) -> dict:
    files = []
    for path in sorted(root.rglob('*')):
        if not path.is_file():
            continue
        relative = path.relative_to(root)
        files.append({'path': str(relative), 'absolute_path': str(path),
                      'bytes': path.stat().st_size,
                      'sha256': hashlib.file_digest(path.open('rb'), 'sha256').hexdigest(),
                      'role': external_role(name, relative)})
    return {'root': str(root), 'git_managed': (root / '.git').exists(),
            'file_count': len(files), 'files': files}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=OUTPUT)
    args = parser.parse_args()
    from check_workspace import assert_workspace
    assert_workspace()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    summary = {'git_repositories': [], 'external_roots': [], 'submodules': []}
    for name, root in [('PX4', PX4), ('Gazebo_assets', ASSETS)]:
        inventory = repository_inventory(root)
        write_json(output / f'{name}_全部已跟踪文件.json', inventory)
        (output / f'{name}_全部已跟踪路径.txt').write_text(
            '\n'.join(item['absolute_path'] for item in inventory['files']) + '\n')
        summary['git_repositories'].append({k: inventory[k] for k in ('root', 'branch', 'head', 'tree', 'tracked_count')})
    raw = git(PX4, 'submodule', 'status', '--recursive')
    (output / 'PX4_子模块状态.txt').write_text(raw)
    for line in raw.splitlines():
        marker = line[0]
        fields = line[1:].split()
        relative = fields[1]
        entry = {'path': relative, 'commit': fields[0], 'status_marker': marker,
                 'initialized': marker != '-'}
        if entry['initialized']:
            inventory = repository_inventory(PX4 / relative)
            key = relative.replace('/', '__')
            write_json(output / f'子模块_{key}.json', inventory)
            entry['tracked_count'] = inventory['tracked_count']
            entry['working_tree_status'] = git(PX4 / relative, 'status', '--porcelain=v1')
        summary['submodules'].append(entry)
    for name, root in EXTERNAL.items():
        inventory = external_inventory(name, root)
        write_json(output / f'{name}_全部外部文件.json', inventory)
        summary['external_roots'].append({k: inventory[k] for k in ('root', 'git_managed', 'file_count')})
    write_json(output / '代码基线总索引.json', summary)
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
