#!/usr/bin/env python3
"""将 CJ 主步快照转换成 Gazebo 运动学基座轨迹，不修改或重置 CJ 状态。"""
from __future__ import annotations

import argparse
import csv
import ctypes as ct
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import sys
from typing import Iterable, Mapping

import numpy as np


ROOT = Path(__file__).resolve().parent
CJ_ROOT = ROOT.parent
G2_ROOT = CJ_ROOT / 'g2'
LOCAL_ROOT = ROOT / '_local'
DEFAULT_LIBRARY = G2_ROOT / 'build_wind/libcj_g2_plant.so'
DEFAULT_CG_MANIFEST = CJ_ROOT / 'g3/assets/rocket_aisheng_d75/manifest.json'
sys.path.insert(0, str(CJ_ROOT))
from check_workspace import assert_workspace


# S 将 NED 向量转为 ENU；D 将模型 FLU 分量转为 CJ FRD 分量。
S_NED_TO_ENU = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
D_FLU_TO_FRD = np.diag([1., -1., -1.])
TRAJECTORY_COLUMNS = (
    'time', 'px', 'py', 'pz', 'qw', 'qx', 'qy', 'qz',
    'vx', 'vy', 'vz', 'wx', 'wy', 'wz',
    'ax', 'ay', 'az', 'alphax', 'alphay', 'alphaz',
)
INPUT_COLUMNS = (
    'time', *(f'motor{i}' for i in range(1, 5)),
    *(f'terrain{i}' for i in range(1, 16)), 'wind_n', 'wind_e', 'wind_d',
)
TIME_TOLERANCE_S = 1e-10


def _vector(values, name: str) -> np.ndarray:
    result = np.asarray(values, dtype=float)
    if result.shape != (3,) or not np.isfinite(result).all():
        raise ValueError(f'{name} 必须是三个有限实数')
    return result


def _rotation_quaternion(rotation: np.ndarray) -> np.ndarray:
    """将已校验的旋转矩阵转换为 wxyz；不使用 Euler 中间表示。"""
    trace = float(np.trace(rotation))
    if trace > 0:
        scale = np.sqrt(trace + 1.) * 2
        q = np.array([scale / 4,
                      (rotation[2, 1] - rotation[1, 2]) / scale,
                      (rotation[0, 2] - rotation[2, 0]) / scale,
                      (rotation[1, 0] - rotation[0, 1]) / scale])
    else:
        index = int(np.argmax(np.diag(rotation)))
        j, k = (index + 1) % 3, (index + 2) % 3
        scale = np.sqrt(1 + rotation[index, index] - rotation[j, j] - rotation[k, k]) * 2
        q = np.zeros(4)
        q[0] = (rotation[k, j] - rotation[j, k]) / scale
        q[index + 1] = scale / 4
        q[j + 1] = (rotation[j, index] + rotation[index, j]) / scale
        q[k + 1] = (rotation[k, index] + rotation[index, k]) / scale
    q /= np.linalg.norm(q)
    if q[0] < 0:
        q = -q
    return q


def transform_row(row: Mapping[str, float], cg_model, anchor=(0., 0., 5.)) -> np.ndarray:
    """以固定名义 CG 外参恢复模型 base 的位置及一、二阶世界状态。"""
    cg_model = _vector(cg_model, '模型坐标中的名义 CG')
    anchor = _vector(anchor, 'ENU 平移 anchor')

    def state(*fields):
        return _vector([float(row[f'state.{field}']) for field in fields], str(fields))

    time = float(row['time'])
    if not np.isfinite(time):
        raise ValueError('采样时间必须有限')
    c = np.array([float(row[f'state.DCM_n2b[{i}]']) for i in range(1, 10)])
    c = c.reshape(3, 3, order='F')
    if (not np.isfinite(c).all() or
            not np.allclose(c @ c.T, np.eye(3), rtol=0, atol=1e-8) or
            abs(np.linalg.det(c) - 1.) > 1e-8):
        raise ValueError(f't={time:.17g} 的 DCM_n2b 不是有效的正交旋转矩阵')
    body_to_world = S_NED_TO_ENU @ c.T
    rotation = body_to_world @ D_FLU_TO_FRD
    cg_position = anchor + S_NED_TO_ENU @ state('x_n_m', 'y_n_m', 'z_n_m')
    # 必须使用机体地速；WindB_vec 是相对气流，不能拿来驱动世界位移。
    cg_velocity = body_to_world @ state('u_b_mps', 'v_b_mps', 'w_b_mps')
    # Accb_mps2 已是惯性加速度的机体分量；这里不减重力。
    cg_acceleration = body_to_world @ state('Accb_mps2[1]', 'Accb_mps2[2]', 'Accb_mps2[3]')
    omega = body_to_world @ state('p_b_rps', 'q_b_rps', 'r_b_rps')
    alpha = body_to_world @ state('p_b_dot', 'q_b_dot', 'r_b_dot')
    lever_world = rotation @ cg_model
    base_position = cg_position - lever_world
    base_velocity = cg_velocity - np.cross(omega, lever_world)
    base_acceleration = (cg_acceleration - np.cross(alpha, lever_world) -
                         np.cross(omega, np.cross(omega, lever_world)))
    quaternion = _rotation_quaternion(rotation)
    result = np.array([time, *base_position, *quaternion, *base_velocity,
                       *omega, *base_acceleration, *alpha], dtype=float)
    if not np.isfinite(result).all():
        raise ValueError(f't={time:.17g} 的轨迹转换出现非有限数值')
    return result


def convert_rows(rows: Iterable[Mapping[str, float]], cg_model,
                 anchor=(0., 0., 5.)) -> np.ndarray:
    """逐样本转换，不重采样、不重定时、不从起点重新定位 CJ。"""
    result = []
    previous_quaternion = None
    for row in rows:
        sample = transform_row(row, cg_model, anchor)
        if result and sample[0] <= result[-1][0]:
            raise ValueError('源时间必须严格递增，不能含重复或倒退样本')
        if previous_quaternion is not None and np.dot(sample[4:8], previous_quaternion) < 0:
            sample[4:8] *= -1
        previous_quaternion = sample[4:8].copy()
        result.append(sample)
    if len(result) < 2:
        raise ValueError('轨迹至少需要两个采样点，不能凭空扩展终点')
    values = np.asarray(result)
    step = values[1, 0] - values[0, 0]
    expected = values[0, 0] + np.arange(len(values)) * step
    if not np.allclose(values[:, 0], expected, rtol=0, atol=TIME_TOLERANCE_S):
        raise ValueError('源时间不是均匀格点；本工具不插值或丢弃样本')
    return values


def _output_schema():
    # 复用当前 G2 头文件推导的 ctypes 布局，不复制或手改生成代码。
    from g2.validate_linux import Output, flatten
    return Output, flatten


def _read_csv(path: Path, expected: tuple[str, ...]) -> np.ndarray:
    with path.open(newline='', encoding='utf-8-sig') as source:
        reader = csv.reader(source)
        columns = next(reader, None)
        if columns != list(expected):
            raise ValueError(f'CSV 字段或顺序不匹配：{path}')
        values = []
        for line, fields in enumerate(reader, 2):
            if len(fields) != len(expected):
                raise ValueError(f'{path}:{line} 列数错误')
            values.append([float(item) for item in fields])
    array = np.asarray(values, dtype=float)
    if array.ndim != 2 or len(array) < 2 or not np.isfinite(array).all():
        raise ValueError(f'CSV 必须至少含两行有限数值：{path}')
    return array


def read_reference(path: Path) -> list[dict[str, float]]:
    Output, flatten = _output_schema()
    columns = ('time', *flatten(Output()).keys())
    if len(columns) != 76:
        raise ValueError('当前 G2 类型接口不是预期的 75 个标量输出')
    values = _read_csv(path, columns)
    return [dict(zip(columns, row)) for row in values]


def library_rows(library: Path, input_path: Path) -> tuple[list[dict[str, float]], dict]:
    """每次 CLI 调用只初始化一个真实库实例；不使用测试 seed 接口。"""
    Output, flatten = _output_schema()
    values = _read_csv(input_path, INPUT_COLUMNS)
    if np.any(values[:, 1:5] < 0) or np.any(values[:, 1:5] > 1):
        raise ValueError('CJ 四路电机指令必须位于 [0,1]')
    lib = ct.CDLL(str(library))
    pointer = ct.POINTER(ct.c_double)
    lib.cj_g2_initialize.argtypes = []
    lib.cj_g2_initialize.restype = ct.c_int
    lib.cj_g2_step_wind.argtypes = [pointer, pointer, pointer, ct.POINTER(Output)]
    lib.cj_g2_step_wind.restype = ct.c_int
    lib.cj_g2_sample_time.argtypes = []
    lib.cj_g2_sample_time.restype = ct.c_double
    lib.cj_g2_step_size.argtypes = []
    lib.cj_g2_step_size.restype = ct.c_double
    lib.cj_g2_output_size.argtypes = []
    lib.cj_g2_output_size.restype = ct.c_size_t
    if lib.cj_g2_output_size() != ct.sizeof(Output):
        raise ValueError('动态库输出大小与当前 G2 类型定义不匹配')
    # 生成库在 initialize 后填充步长，不能在其前检查。
    status = lib.cj_g2_initialize()
    if status != 0:
        raise RuntimeError(f'CJ initialize 失败（{status}）；每个模型用新进程，不做隐式 reset')
    step = float(lib.cj_g2_step_size())
    if not np.isfinite(step) or step <= 0:
        raise ValueError('动态库步长必须是有限正数')
    expected = np.arange(len(values)) * step
    if not np.allclose(values[:, 0], expected, rtol=0, atol=TIME_TOLERANCE_S):
        raise ValueError(f'库输入必须从零开始并严格匹配 {step:.17g} s 格点')
    rows = []
    for index, row in enumerate(values):
        output = Output()
        status = lib.cj_g2_step_wind(
            (ct.c_double * 4)(*row[1:5]), (ct.c_double * 15)(*row[5:20]),
            (ct.c_double * 3)(*row[20:23]), ct.byref(output))
        if status != 0:
            raise RuntimeError(f'CJ 第 {index} 个样本计算失败（{status}）')
        # step 内已先保存主步输出再积分；累计模型时间已比快照前进一个子步。
        sample_time = float(lib.cj_g2_sample_time())
        if abs(sample_time - row[0]) > TIME_TOLERANCE_S:
            raise ValueError(f'第 {index} 个模型快照时间 {sample_time} 与输入 {row[0]} 不一致')
        flat = flatten(output)
        if not np.isfinite(list(flat.values())).all():
            raise ValueError(f't={sample_time} 模型输出非有限')
        rows.append({'time': sample_time, **flat})
    return rows, {'sample_clock': 'cj_g2_sample_time', 'step_s': step,
                  'initialization': 'generated initialize only; no rigid-body seed',
                  'output_bytes': ct.sizeof(Output)}


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def _identity(path: Path) -> dict:
    return {'path': str(path.resolve()), 'sha256': _sha256(path), 'size_bytes': path.stat().st_size}


def _source_metadata(directory: Path) -> list[dict]:
    result = []
    for name in ('G2_CJ_Plant_Export.slx', 'G2_CJ_Plant_Export.h',
                 'G2_CJ_Plant_Export_types.h', 'G2_CJ_Plant_Export.c',
                 'G2_CJ_Plant_Export_data.c', 'validation_status.ini'):
        path = directory / name
        if path.is_file():
            identity = _identity(path)
            if path.suffix == '.h':
                match = re.search(r'Model version\s*:\s*([^\r\n]+)', path.read_text())
                if match:
                    identity['declared_model_version'] = match.group(1).strip()
            result.append(identity)
    return result


def load_cg_model(override=None) -> tuple[np.ndarray, dict]:
    if override is not None:
        return _vector(override, '--cg-model'), {'kind': 'explicit fixed FLU offset'}
    data = json.loads(DEFAULT_CG_MANIFEST.read_text())
    reference = data['px4_reference']
    if reference['reference_pose'] != 'zero_joint_positions':
        raise ValueError('D75 CG 来源不是固定零关节名义重心')
    cg = _vector(reference['assembly_nominal_cg_flu_m'], 'D75 名义 CG')
    return cg, {'kind': 'D75 fixed assembly nominal CG',
                'reference_pose': reference['reference_pose'],
                'manifest': _identity(DEFAULT_CG_MANIFEST)}


def _workspace_manifest(workspace: dict) -> dict:
    return {key: {name: str(value) if isinstance(value, Path) else value
                  for name, value in item.items()} for key, item in workspace.items()}


def write_trajectory(path: Path, values: np.ndarray, manifest: dict) -> Path:
    path = path.resolve()
    if not path.is_relative_to(LOCAL_ROOT.resolve()):
        raise ValueError(f'轨迹只允许写入独立输出目录：{LOCAL_ROOT}')
    manifest_path = path.with_suffix('.manifest.json')
    if path.exists() or manifest_path.exists():
        raise FileExistsError(f'不覆盖既有轨迹或清单：{path}')
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', newline='', encoding='utf-8') as output:
        writer = csv.writer(output)
        writer.writerow(TRAJECTORY_COLUMNS)
        writer.writerows([[format(value, '.17g') for value in row] for row in values])
    manifest = {**manifest, 'trajectory': _identity(path),
                'columns': list(TRAJECTORY_COLUMNS), 'samples': len(values),
                'first_time_s': float(values[0, 0]), 'last_time_s': float(values[-1, 0]),
                'sample_step_s': float(values[1, 0] - values[0, 0])}
    with manifest_path.open('x', encoding='utf-8') as output:
        json.dump(manifest, output, ensure_ascii=False, indent=2, allow_nan=False)
        output.write('\n')
    return manifest_path


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    sources = parser.add_mutually_exclusive_group(required=True)
    sources.add_argument('--reference', type=Path, help='当前 CJ 75 输出参考 CSV')
    sources.add_argument('--library', type=Path, help=f'CJ 动态库；当前路径 {DEFAULT_LIBRARY}')
    parser.add_argument('--input', type=Path, help='库模式输入，time/4电机/15地形/3风')
    parser.add_argument('--output', type=Path, help='kinematic/_local 下的新 CSV；缺省自动生成目录')
    parser.add_argument('--anchor', type=float, nargs=3, default=(0., 0., 5.),
                        metavar=('EAST', 'NORTH', 'UP'), help='只平移显示原点，默认 0 0 5 m')
    parser.add_argument('--cg-model', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                        help='固定模型 FLU 重心偏移；缺省读取 D75 名义 CG')
    args = parser.parse_args(argv)
    try:
        # 在读取动力学、创建输出和加载 .so 之前检查两个仓库分支。
        workspace = assert_workspace()
        if args.library and not args.input:
            raise ValueError('--library 模式必须同时指定 --input')
        if args.reference and args.input:
            raise ValueError('--reference 模式不接受 --input')
        cg_model, cg_source = load_cg_model(args.cg_model)
        anchor = _vector(args.anchor, '--anchor')
        if args.reference:
            source_path = args.reference.resolve(strict=True)
            rows = read_reference(source_path)
            source = {'mode': 'reference', 'reference': _identity(source_path),
                      'related_metadata': _source_metadata(source_path.parent)}
        else:
            source_path = args.input.resolve(strict=True)
            library = args.library.resolve(strict=True)
            rows, timing = library_rows(library, source_path)
            source = {'mode': 'library', 'input': _identity(source_path),
                      'library': _identity(library), **timing,
                      'schema_header': _identity(G2_ROOT / 'wind_code/G2_CJ_Plant_Export_types.h')}
            if library == DEFAULT_LIBRARY.resolve():
                source['declared_build_inputs'] = _source_metadata(G2_ROOT / 'wind_code')
                source['build_provenance_note'] = '记录当前构建输入及二进制身份；不以路径代替二进制哈希'
        values = convert_rows(rows, cg_model, anchor)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        output = args.output or LOCAL_ROOT / f'{source_path.stem}_{stamp}' / 'trajectory.csv'
        manifest = {'schema_version': 1, 'source': source,
                    'workspace': _workspace_manifest(workspace),
                    'cg_model_flu_m': cg_model.tolist(), 'cg_source': cg_source,
                    'anchor_enu_m': anchor.tolist(), 'anchor_operation': 'translation only',
                    'orientation': 'wxyz; model FLU to world ENU',
                    'vectors': 'world ENU; acceleration is inertial, gravity retained',
                    'position_reference': 'Gazebo model base origin',
                    'time_operation': 'preserve source samples; no resampling/rebase/extrapolation',
                    'rotation': 'S_NED_TO_ENU * transpose(DCM_n2b) * diag(1,-1,-1)',
                    'lever_arm': 'base=CG-R*cg_model; v-=omega cross r; a-=alpha cross r+omega cross(omega cross r)'}
        manifest_path = write_trajectory(output, values, manifest)
        print(json.dumps({'trajectory': str(output.resolve()),
                          'manifest': str(manifest_path), 'samples': len(values)}, ensure_ascii=False))
        return 0
    except (ValueError, RuntimeError, OSError, KeyError) as error:
        print(f'CJ 轨迹生成失败：{error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
