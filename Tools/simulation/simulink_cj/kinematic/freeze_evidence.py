#!/usr/bin/env python3
"""只读固化独立场景证据；原件保留，库版本不符时明确标为期望产物缺失。"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil
import sys
import tarfile

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from check_workspace import assert_workspace

EXCLUDED = {'_local', 'cache', '__pycache__', '.pytest_cache', '.mypy_cache', '.ruff_cache'}


def sha(path):
    with path.open('rb') as source:
        return hashlib.file_digest(source, 'sha256').hexdigest()


class HashReader:
    """按 tar 实际读取的字节计算摘要，避免把另一轮读取误当归档内容。"""
    def __init__(self, source):
        self.source = source
        self.digest = hashlib.sha256()

    def read(self, size=-1):
        value = self.source.read(size)
        self.digest.update(value)
        return value


def add_file(archive, source, name):
    before = source.stat()
    info = tarfile.TarInfo(name)
    info.size, info.mtime, info.mode = before.st_size, int(before.st_mtime), 0o644
    with source.open('rb') as incoming:
        reader = HashReader(incoming)
        archive.addfile(info, reader)
    archived_sha = reader.digest.hexdigest()
    return {'path': name, 'size_bytes': info.size, 'sha256': archived_sha,
            'source': str(source.resolve()), 'source_unchanged': sha(source) == archived_sha}


def source_files():
    return sorted(path for path in ROOT.rglob('*') if path.is_file()
                  and not set(path.relative_to(ROOT).parts) & EXCLUDED
                  and path.suffix not in {'.pyc', '.pyo'})


def copy_snapshot(source, dest, current, category):
    key = str(source)
    if key in current:
        return current[key]
    record = {'source': key, 'status': 'missing_current_file'}
    if source.is_file():
        source_sha = sha(source)
        relative = Path(category) / f'{source_sha}_{source.name}'
        target = dest / relative
        target.parent.mkdir(exist_ok=True)
        # 内容相同的同名文件去重；每一个来源路径仍保留自己的检查结果。
        if not target.exists():
            shutil.copyfile(source, target)
        snapshot_sha = sha(target)
        unchanged = snapshot_sha == source_sha == sha(source)
        record.update(status='saved_current_snapshot' if unchanged else 'unstable_current_snapshot',
                      archive_path=relative.as_posix(), sha256=snapshot_sha,
                      size_bytes=target.stat().st_size, source_unchanged=unchanged)
    current[key] = record
    return record


def freeze(name, runs):
    if not name or Path(name).name != name or name in {'.', '..'}:
        raise ValueError('--name 必须是新的单层目录名')
    workspace = assert_workspace()
    cases = []
    for run in runs:
        run = run.resolve()
        case = json.loads((run / 'case.json').read_text())
        report = json.loads((run / 'run.json').read_text())
        # 失败但已结束的运行同样有审计价值；正在运行的文件不作为完成证据。
        if report.get('status') not in {'completed', 'failed', 'complete', 'finished'}:
            raise ValueError(f'运行尚未结束，不能固化：{run}')
        cases.append((run, case, report))
    if len({str(run) for run, _, _ in cases}) != len(cases):
        raise ValueError('--runs 不得重复指向同一运行目录')
    dest = ROOT / '_local/evidence' / name
    dest.mkdir(parents=True, exist_ok=False)
    manifest = {'created_utc': datetime.now(timezone.utc).isoformat(),
                'command': [sys.executable, str(Path(__file__).resolve()), *sys.argv[1:]],
                'policy': '只读保留原件；当前源码快照不冒充运行时源码；期望库或输入不符即记录missing',
                'workspace': {k: {field: str(value) if isinstance(value, Path) else value
                                  for field, value in item.items()} for k, item in workspace.items()},
                'source_files': [], 'archives': [], 'libraries': {}, 'inputs': {},
                'build_metadata': {}, 'cases': []}

    source_tar = dest / 'current_source.tar.gz'
    with tarfile.open(source_tar, 'x:gz') as archive:
        for path in source_files():
            manifest['source_files'].append(add_file(archive, path, path.relative_to(ROOT).as_posix()))
    source_by_name = {item['path']: item for item in manifest['source_files']}
    manifest['archives'].append({'path': source_tar.name, 'sha256': sha(source_tar),
                                 'size_bytes': source_tar.stat().st_size})

    # 即使某 case 只使用合成轨迹，也保存当前四个主要库，并明确这是当前快照。
    default_libraries = [ROOT / '_local/build/lib' / filename for filename in
                         ('libcj-physics-dartsim-plugin.so', 'libcj-prescribed-state.so',
                          'libcj-kinematic-driver.so')]
    default_libraries.append(ROOT.parent / 'g2/build_wind/libcj_g2_plant.so')
    for path in default_libraries:
        copy_snapshot(path.resolve(), dest, manifest['libraries'], 'libraries')

    # 私有依赖来源和实际 CMake 解析结果属于构建上下文，单独保存当前快照。
    for path in (ROOT / '_local/dependencies.json', ROOT / '_local/build/CMakeCache.txt'):
        copy_snapshot(path.resolve(), dest, manifest['build_metadata'], 'build_metadata')

    missing_expected = 0
    missing_inputs = 0
    for index, (run, case, report) in enumerate(cases, 1):
        tar_path = dest / f'case_{index:03d}.tar.gz'
        item = {'run': str(run), 'name': case.get('name'), 'run_status': report.get('status'),
                'archive': tar_path.name, 'files': [], 'excluded_mesh_files': [],
                'library_checks': [], 'input_checks': [], 'source_checks': []}
        with tarfile.open(tar_path, 'x:gz') as archive:
            for path in sorted(run.rglob('*')):
                if not path.is_file():
                    continue
                relative = path.relative_to(run)
                # 仅略过生成目录中的网格；model.sdf、manifest、INI、日志和 protobuf 均保留。
                if ('generated' in relative.parts and
                        (path.suffix.lower() in {'.dae', '.stl', '.obj', '.ply', '.glb', '.gltf'})):
                    item['excluded_mesh_files'].append(relative.as_posix())
                    continue
                item['files'].append(add_file(archive, path, relative.as_posix()))
        manifest['archives'].append({'path': tar_path.name, 'sha256': sha(tar_path),
                                     'size_bytes': tar_path.stat().st_size})

        expected_libraries = dict(case.get('library_sha256', {}))
        if case.get('cj_library'):
            expected_libraries[case['cj_library']] = case.get('cj_library_sha256')
        # 未带摘要的旧 case 也保存其声明的实际库，但不得宣称匹配过运行版本。
        for key in ('backend', 'driver', 'gimbal'):
            if case.get(key):
                expected_libraries.setdefault(case[key], None)
        for filename, expected in expected_libraries.items():
            path = Path(filename)
            if not path.is_absolute():
                path = run / path
            saved = copy_snapshot(path.resolve(), dest, manifest['libraries'], 'libraries')
            matches = (bool(expected) and saved.get('source_unchanged') is True
                       and saved.get('sha256') == expected)
            status = 'matched_and_saved' if matches else 'missing_expected_binary' if expected else 'unverified_current_only'
            item['library_checks'].append({'source': str(path.resolve()), 'expected_sha256': expected,
                                           'current_snapshot': saved, 'matches_case': bool(matches),
                                           'status': status})
            missing_expected += status == 'missing_expected_binary'

        # 原始轨迹或 CJ 输入通常在运行目录之外，必须按 case 摘要保存真实文件。
        for field in ('source_csv', 'cj_input'):
            if not case.get(field):
                continue
            path = Path(case[field])
            if not path.is_absolute():
                path = run / path
            expected = case.get(field + '_sha256')
            saved = copy_snapshot(path.resolve(), dest, manifest['inputs'], 'inputs')
            matches = (bool(expected) and saved.get('source_unchanged') is True
                       and saved.get('sha256') == expected)
            item['input_checks'].append({'field': field, 'source': str(path.resolve()),
                                         'expected_sha256': expected, 'current_snapshot': saved,
                                         'matches_case': bool(matches),
                                         'status': 'matched_and_saved' if matches else 'missing_expected_input'})
            missing_inputs += not matches

        recorded = case.get('source_sha256', {})
        for filename, expected in sorted(recorded.items()):
            actual = source_by_name.get(filename)
            matches = bool(actual and actual['source_unchanged'] and actual['sha256'] == expected)
            item['source_checks'].append({'path': filename, 'expected_sha256': expected,
                                          'current_sha256': actual['sha256'] if actual else None,
                                          'matches_case': matches,
                                          'status': 'matched' if matches else 'missing_recorded_source_version'})
        item['extra_current_sources'] = sorted(set(source_by_name) - set(recorded))
        item['source_record_available'] = bool(recorded)
        item['source_snapshot_matches_case'] = (bool(recorded) and not item['extra_current_sources']
                                                and all(entry['matches_case'] for entry in item['source_checks']))
        manifest['cases'].append(item)

    manifest['missing_expected_binaries'] = missing_expected
    manifest['missing_expected_inputs'] = missing_inputs
    manifest['status'] = 'incomplete_expected_artifacts' if missing_expected or missing_inputs else 'frozen'
    manifest_path = dest / 'manifest.json'
    with manifest_path.open('x', encoding='utf-8') as output:
        json.dump(manifest, output, ensure_ascii=False, indent=2, allow_nan=False)
        output.write('\n')
    # 包外清单便于常规 sha256sum -c；tar 内每个文件的摘要见 manifest.json。
    with (dest / 'SHA256SUMS').open('x', encoding='utf-8') as output:
        for path in sorted(dest.rglob('*')):
            if path.is_file() and path.name != 'SHA256SUMS':
                output.write(f'{sha(path)}  {path.relative_to(dest).as_posix()}\n')
    return dest, manifest


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name', required=True, help='_local/evidence 下的新单层目录名')
    parser.add_argument('--runs', type=Path, nargs='+', required=True, help='已结束的运行目录，保留原件')
    args = parser.parse_args(argv)
    try:
        dest, manifest = freeze(args.name, args.runs)
        print(f'证据目录：{dest}\n期望库缺失数：{manifest["missing_expected_binaries"]}'
              f'\n期望输入缺失数：{manifest["missing_expected_inputs"]}')
        # 缺少原版本库或输入时返回 2，不能把不完整固化当成完全复现。
        return 2 if manifest['missing_expected_binaries'] or manifest['missing_expected_inputs'] else 0
    except Exception as error:
        print(f'固化失败：{error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
