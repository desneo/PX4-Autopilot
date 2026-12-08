#!/usr/bin/env python3
"""生产CJ C ABI与MATLAB Normal主步对照；每组在独立进程初始化一次。"""
from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

try:
    from .model import OUTPUT_KEYS, Plant, STEP_NS
except ImportError:
    from model import OUTPUT_KEYS, Plant, STEP_NS


ROOT = Path(__file__).resolve().parent
MODEL_ROOT = ROOT.parent/'model_source'
CASES = ('nominal', 'wind_low_density')
TIME_TOLERANCE_S = 1e-12
NAV_COLUMNS = tuple('nav_init.'+name for name in (
    *(f'position_ned_m[{i}]' for i in range(1, 4)),
    *(f'velocity_body_mps[{i}]' for i in range(1, 4)),
    *(f'attitude_q_nb[{i}]' for i in range(1, 5)),
    *(f'body_rates_rps[{i}]' for i in range(1, 4)),
    *(f'origin_lla[{i}]' for i in range(1, 4))))
INPUT_COLUMNS = ('time', *(f'motor{i}' for i in range(1, 5)),
                 *(f'environment.gravity_ned_mps2[{i}]' for i in range(1, 4)),
                 *(f'environment.wind_ned_mps[{i}]' for i in range(1, 4)),
                 'environment.temperature_K', 'environment.pressure_Pa',
                 'environment.density_kgpm3', 'environment.speed_of_sound_mps',
                 *(f'environment.terrain15_m[{i}]' for i in range(1, 16)))
OUTPUT_COLUMNS = ('time', *OUTPUT_KEYS)


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path: Path, values):
    path.write_text(json.dumps(values, ensure_ascii=False, allow_nan=False, indent=2)+'\n')


def read_csv(path: Path, columns) -> list[list[float]]:
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.reader(stream)
        if next(reader, None) != list(columns):
            raise ValueError(f'CSV字段/顺序不符合生产契约：{path}')
        rows = []
        for line, cells in enumerate(reader, 2):
            if len(cells) != len(columns):
                raise ValueError(f'{path}:{line}字段数量错误')
            row = [float(cell) for cell in cells]
            if not all(math.isfinite(value) for value in row):
                raise ValueError(f'{path}:{line}含非有限数')
            rows.append(row)
    if not rows:
        raise ValueError(f'CSV没有数值行：{path}')
    return rows


def source_files(args, case: str) -> dict[str, Path]:
    files = {
        'library': args.library.resolve(strict=True),
        'nav_init': (args.reference_dir/'nav_init.csv').resolve(strict=True),
        'input': (args.reference_dir/f'{case}_input.csv').resolve(strict=True),
        'normal_output': (args.reference_dir/f'{case}_normal_output.csv').resolve(strict=True),
        'slx': (args.model_root/'CJ_Gazebo_Plant.slx').resolve(strict=True),
        'bus_types': (args.model_root/'config/CJ_BusTypes.mat').resolve(strict=True),
        'adapter_c': ROOT/'cj_model_api.c', 'adapter_h': ROOT/'cj_model_api.h',
        'python_binding': ROOT/'model.py', 'comparison_tool': Path(__file__).resolve(),
    }
    generated = args.model_root/'generated/linux_ert/code/CJ_Gazebo_Plant_ert_rtw'
    if not (generated/'CJ_Gazebo_Plant.c').is_file():
        raise ValueError('缺少本次Linux生成代码')
    for path in sorted(generated.iterdir()):
        if path.is_file() and path.suffix in ('.c', '.h'):
            files['generated/'+path.name] = path
    return files


def validate_inputs(inputs, normal, nav):
    if len(nav) != 1 or len(inputs) != len(normal) or len(inputs) < 2:
        raise ValueError('导航初值须一行，输入/Normal须等长且至少两行')
    errors = []
    for index, (row, expected) in enumerate(zip(inputs, normal)):
        stamp = index*STEP_NS/1e9
        error = max(abs(row[0]-stamp), abs(expected[0]-stamp), abs(row[0]-expected[0]))
        if error > TIME_TOLERANCE_S:
            raise ValueError(f'输入/Normal时间必须从0按1ms同源连续：row={index},time={row[0]}/{expected[0]}')
        errors.append(error)
        if not all(0 <= value <= 1 for value in row[1:5]):
            raise ValueError(f'第{index}行电机输入不在[0,1]')
        if math.hypot(*row[5:8]) <= 0 or any(value <= 0 for value in row[11:15]):
            raise ValueError(f'第{index}行环境重力或大气正值校验失败')
    return max(errors)


def compare(case, actual, normal, abs_tol, rel_tol):
    fields = {}
    total_failures = 0
    for column, name in enumerate(OUTPUT_KEYS, 1):
        differences = [abs(row[column]-ref[column]) for row, ref in zip(actual, normal)]
        ratios = [difference/(abs_tol+rel_tol*abs(ref[column]))
                  for difference, ref in zip(differences, normal)]
        worst_abs = max(range(len(differences)), key=differences.__getitem__)
        worst_ratio = max(range(len(ratios)), key=ratios.__getitem__)
        relative = [(difference/abs(ref[column]), i) for i, (difference, ref) in
                    enumerate(zip(differences, normal)) if ref[column] != 0]
        maximum_relative, relative_index = max(relative, default=(0.0, 0))
        failures = [i for i, ratio in enumerate(ratios) if ratio > 1]
        total_failures += len(failures)
        fields[name] = {
            'max_abs': differences[worst_abs], 'max_abs_time_s': actual[worst_abs][0],
            'actual_at_max_abs': actual[worst_abs][column],
            'normal_at_max_abs': normal[worst_abs][column],
            'max_relative_nonzero_reference': maximum_relative,
            'max_relative_time_s': actual[relative_index][0],
            'zero_reference_max_abs': max((difference for difference, ref in zip(differences, normal)
                                           if ref[column] == 0), default=0),
            'max_tolerance_ratio': ratios[worst_ratio], 'max_ratio_time_s': actual[worst_ratio][0],
            'failed_samples': len(failures),
            'first_failure_time_s': actual[failures[0]][0] if failures else None,
        }
    worst_field = max(fields, key=lambda key: fields[key]['max_tolerance_ratio'])
    return {'case': case, 'status': 'passed' if total_failures == 0 else 'failed',
            'failed_scalar_samples': total_failures, 'fields': fields,
            'worst_field': worst_field, 'worst_tolerance_ratio': fields[worst_field]['max_tolerance_ratio'],
            'max_absolute_error': max(field['max_abs'] for field in fields.values())}


def write_outputs(path, rows):
    with path.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(OUTPUT_COLUMNS)
        writer.writerows([[format(value, '.17g') for value in row] for row in rows])


def run_case(args):
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {'case': args.case, 'status': 'error'}
    try:
        files = source_files(args, args.case)
        fingerprints = {role: {'path': str(path), 'sha256': sha(path)} for role, path in files.items()}
        nav = read_csv(files['nav_init'], NAV_COLUMNS)
        inputs = read_csv(files['input'], INPUT_COLUMNS)
        normal = read_csv(files['normal_output'], OUTPUT_COLUMNS)
        maximum_time_error = validate_inputs(inputs, normal, nav)
        plant = Plant(args.library)
        major = plant.initialize(nav[0], inputs[0][1:5], inputs[0][5:])
        actual = [[0., *(major[key] for key in OUTPUT_KEYS)]]
        minor_rows = [actual[0]]
        for index in range(1, len(inputs)):
            previous, current = inputs[index-1], inputs[index]
            # 前一区间严格保持其输入，advance只返回未提交下一离散采样的minor端点。
            minor = plant.advance(previous[1:5], previous[5:])
            expected_ns = index*STEP_NS
            if plant.time_ns != expected_ns:
                raise ValueError('生产Plant推进后时钟不匹配')
            minor_rows.append([expected_ns/1e9, *(minor[key] for key in OUTPUT_KEYS)])
            # Normal基准是当前时间实际输入对应的major右侧输出，每个时刻只提交一次。
            major = plant.prepare(current[1:5], current[5:])
            if plant.time_ns != expected_ns:
                raise ValueError('prepare意外推进了时钟')
            actual.append([expected_ns/1e9, *(major[key] for key in OUTPUT_KEYS)])
        # 最后一行仅prepare，绝不为获取输出隐藏推进到0.201s。
        write_outputs(args.output_dir/'linux_output.csv', actual)
        write_outputs(args.output_dir/'linux_endpoint_minor.csv', minor_rows)
        unchanged = all(sha(path) == fingerprints[role]['sha256'] for role, path in files.items())
        if not unchanged:
            raise ValueError('比较期间模型/库/输入来源发生变化，结果不能归因同一来源')
        report = compare(args.case, actual, normal, args.abs_tol, args.rel_tol)
        report.update(samples=len(actual), fields_count=len(OUTPUT_KEYS), final_time_ns=plant.time_ns,
                      calls={'initialize': 1, 'advance': len(inputs)-1, 'prepare': len(inputs)-1},
                      model_metadata=plant.metadata, source_sha256=fingerprints,
                      source_unchanged=unchanged, max_time_error_s=maximum_time_error,
                      tolerance={'abs': args.abs_tol, 'relative': args.rel_tol,
                                 'criterion': 'abs(actual-normal) <= abs_tol + rel_tol*abs(normal)',
                                 'relative_reporting': '仅非零Normal计算相对误差；零参考误差另列'},
                      semantics='t0 major；旧输入1ms推进至minor端点；本时刻实际输入prepare得major；末端不多推进')
    except Exception as error:
        report['error'] = str(error)
    write_json(args.output_dir/'report.json', report)
    print(json.dumps({key: report.get(key) for key in ('case', 'status', 'max_absolute_error',
                                                     'worst_field', 'worst_tolerance_ratio', 'error')}, ensure_ascii=False))
    return 0 if report['status'] == 'passed' else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', type=Path, default=ROOT/'_local/build/libcj_plant.so')
    parser.add_argument('--model-root', type=Path, default=MODEL_ROOT)
    parser.add_argument('--reference-dir', type=Path, default=MODEL_ROOT/'reference')
    parser.add_argument('--output-dir', type=Path)
    parser.add_argument('--abs-tol', type=float, default=1e-7)
    parser.add_argument('--rel-tol', type=float, default=1e-8)
    parser.add_argument('--case', choices=CASES, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if not (math.isfinite(args.abs_tol) and math.isfinite(args.rel_tol) and args.abs_tol > 0 and args.rel_tol >= 0):
        parser.error('误差阈值须为有限数，绝对阈值为正、相对阈值非负')
    args.library, args.model_root, args.reference_dir = (path.resolve(strict=True) for path in
                                                       (args.library, args.model_root, args.reference_dir))
    if args.case:
        if args.output_dir is None:
            parser.error('子进程必须指定独立输出目录')
        return run_case(args)
    sys.path.insert(0, str(ROOT.parent))
    from check_workspace import assert_workspace
    workspace = json.loads(json.dumps(assert_workspace(), default=str))
    output = args.output_dir or ROOT/'_local'/('model_comparison_'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ'))
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    reports = []
    common_sources = None
    provenance_errors = []
    for case in CASES:
        command = [sys.executable, '-B', str(Path(__file__).resolve()), '--case', case,
                   '--library', str(args.library), '--model-root', str(args.model_root),
                   '--reference-dir', str(args.reference_dir), '--output-dir', str(output/case),
                   '--abs-tol', str(args.abs_tol), '--rel-tol', str(args.rel_tol)]
        completed = subprocess.run(command, capture_output=True, text=True, timeout=60)
        (output/f'{case}.stdout.txt').write_text(completed.stdout)
        (output/f'{case}.stderr.txt').write_text(completed.stderr)
        report_path = output/case/'report.json'
        report = json.loads(report_path.read_text()) if report_path.is_file() else {
            'case': case, 'status': 'error', 'error': completed.stderr or '子进程未生成报告'}
        fingerprints = report.get('source_sha256', {})
        same_source = {key: value['sha256'] for key, value in fingerprints.items()
                       if key not in ('input', 'normal_output')}
        if not same_source:
            provenance_errors.append(f'{case}缺少模型来源指纹')
        elif common_sources is None:
            common_sources = same_source
        elif same_source != common_sources:
            provenance_errors.append(f'{case}与首组使用的模型/库/导航初值/比较工具来源不一致')
        reports.append({'case': case, 'status': report['status'], 'returncode': completed.returncode,
                        'report': str(report_path), 'max_absolute_error': report.get('max_absolute_error'),
                        'worst_field': report.get('worst_field'),
                        'worst_tolerance_ratio': report.get('worst_tolerance_ratio'),
                        'failed_scalar_samples': report.get('failed_scalar_samples'), 'error': report.get('error')})
    summary = {'status': 'passed' if not provenance_errors and all(report['status'] == 'passed' for report in reports) else 'failed',
               'cases': reports, 'abs_tol': args.abs_tol, 'rel_tol': args.rel_tol,
               'independent_case_processes': True, 'output_dir': str(output),
               'workspace': workspace, 'common_source_sha256': common_sources,
               'provenance_errors': provenance_errors}
    write_json(output/'summary.json', summary)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if summary['status'] == 'passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
