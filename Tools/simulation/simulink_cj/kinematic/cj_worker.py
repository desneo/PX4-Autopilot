#!/usr/bin/env python3
"""每机独立 CJ 动态库进程：仅按物理步请求计算，通过 Unix socket 返回完整端点。"""
from __future__ import annotations

import argparse
import ctypes as ct
from datetime import datetime, timezone
import json
from pathlib import Path
import signal
import socket
import struct
import sys

import numpy as np

import cj_playback as playback


class State(ct.Structure):
    _fields_ = [('p', ct.c_double * 3), ('q', ct.c_double * 4),
                ('v', ct.c_double * 3), ('w', ct.c_double * 3),
                ('a', ct.c_double * 3), ('alpha', ct.c_double * 3)]


class Frame(ct.Structure):
    _fields_ = [('abi_version', ct.c_uint32), ('struct_size', ct.c_uint32),
                ('seq', ct.c_uint64), ('start_ns', ct.c_int64), ('end_ns', ct.c_int64),
                ('start', State), ('end', State)]


def check_abi():
    if (sys.byteorder != 'little' or ct.sizeof(State) != 152 or ct.sizeof(Frame) != 336 or
            [getattr(Frame, name).offset for name, _ in Frame._fields_] != [0, 4, 8, 16, 24, 32, 184]):
        raise RuntimeError('需要 little-endian、State=152、Frame=336 的共享 C ABI')


def state_values(state):
    return [value for name, _ in State._fields_ for value in getattr(state, name)]


def as_state(trajectory):
    state = State()
    offset = 1  # trajectory[0] 是真实 sample_time，C 状态不含时间字段。
    for name, array_type in State._fields_:
        count = array_type._length_
        setattr(state, name, array_type(*trajectory[offset:offset + count]))
        offset += count
    return state


def read_request(connection):
    """完整读 16 字节。帧间 EOF 正常结束，半包 EOF 明确失败，均不重连。"""
    chunks = bytearray()
    while len(chunks) < 16:
        chunk = connection.recv(16 - len(chunks))
        if not chunk:
            if chunks:
                raise RuntimeError(f'请求断链：只收到 {len(chunks)}/16 字节')
            return None
        chunks.extend(chunk)
    return struct.unpack('<qq', chunks)


class Plant:
    def __init__(self, library, input_path, cg, anchor, emit):
        self.Output, self.flatten = playback._output_schema()
        self.values = playback._read_csv(input_path, playback.INPUT_COLUMNS)
        if np.any(self.values[:, 1:5] < 0) or np.any(self.values[:, 1:5] > 1):
            raise ValueError('CJ 四路电机指令必须位于 [0,1]')
        self.lib = ct.CDLL(str(library))
        pointer = ct.POINTER(ct.c_double)
        for name, result in [('cj_g2_initialize', ct.c_int),
                             ('cj_g2_sample_time', ct.c_double),
                             ('cj_g2_step_size', ct.c_double),
                             ('cj_g2_output_size', ct.c_size_t)]:
            function = getattr(self.lib, name)
            function.argtypes = []
            function.restype = result
        self.lib.cj_g2_step_wind.argtypes = [pointer, pointer, pointer, ct.POINTER(self.Output)]
        self.lib.cj_g2_step_wind.restype = ct.c_int
        if self.lib.cj_g2_output_size() != ct.sizeof(self.Output):
            raise ValueError('动态库输出大小与当前 G2 类型定义不匹配')
        if self.lib.cj_g2_initialize() != 0:
            raise RuntimeError('CJ initialize 失败；禁止隐式 reset 或同进程多机')
        step = float(self.lib.cj_g2_step_size())
        if not np.isfinite(step) or abs(step - .001) > 1e-12:
            raise ValueError(f'当前 worker 需要 CJ 固定 1ms 子步，实际 {step}')
        self.step_ns = 1000000
        expected = np.arange(len(self.values)) * step
        if not np.allclose(self.values[:, 0], expected, rtol=0, atol=playback.TIME_TOLERANCE_S):
            raise ValueError('输入必须是从零开始的完整 1ms 格点，不能插值或跳样本')
        self.max_ns = (len(self.values) - 1) * self.step_ns
        self.cg, self.anchor, self.emit = cg, anchor, emit
        self.sample_index = -1
        self.cached = None
        self.previous_quaternion = None

    def sample(self):
        index = self.sample_index + 1
        row = self.values[index]
        output = self.Output()
        result = self.lib.cj_g2_step_wind(
            (ct.c_double * 4)(*row[1:5]), (ct.c_double * 15)(*row[5:20]),
            (ct.c_double * 3)(*row[20:23]), ct.byref(output))
        if result != 0:
            raise RuntimeError(f'CJ 第 {index} 样本计算失败：{result}')
        sample_time = float(self.lib.cj_g2_sample_time())
        if not np.isfinite(sample_time) or abs(sample_time - row[0]) > playback.TIME_TOLERANCE_S:
            raise RuntimeError(f'CJ sample_time={sample_time} 与输入 t={row[0]} 不一致')
        flat = self.flatten(output)
        if not np.isfinite(list(flat.values())).all():
            raise RuntimeError(f'CJ t={sample_time} 输出非有限')
        trajectory = playback.transform_row({'time': sample_time, **flat}, self.cg, self.anchor)
        if self.previous_quaternion is not None and np.dot(trajectory[4:8], self.previous_quaternion) < 0:
            trajectory[4:8] *= -1
        self.previous_quaternion = trajectory[4:8].copy()
        self.sample_index, self.cached = index, trajectory
        self.emit({'event': 'sample', 'request_seq': self.active_seq,
                   'index': index, 'sample_time_s': sample_time,
                   'input': dict(zip(playback.INPUT_COLUMNS, row.tolist())),
                   'output': flat, 'trajectory': trajectory.tolist()})

    def frame(self, seq, start, end):
        expected_start = max(self.sample_index, 0) * self.step_ns
        if start != expected_start or end <= start or end % self.step_ns or end > self.max_ns:
            raise ValueError(f'请求时间非法：[{start},{end}]；需要 start={expected_start}、'
                             f'正向 1ms 格点且 end<={self.max_ns}')
        self.active_seq = seq
        # 首请求才求 t=0；保存当前主步快照后库内部已向前积分一个子步。
        if self.sample_index < 0:
            self.sample()
        first = self.cached.copy()
        while self.sample_index * self.step_ns < end:
            self.sample()
        frame = Frame(1, ct.sizeof(Frame), seq, start, end, as_state(first), as_state(self.cached))
        return frame


def local_path(path, label):
    path = path.resolve()
    if not path.is_relative_to(playback.LOCAL_ROOT.resolve()):
        raise ValueError(f'{label} 只能位于 {playback.LOCAL_ROOT}')
    if path.exists() or path.is_symlink():
        raise FileExistsError(f'{label} 不覆盖已有文件：{path}')
    return path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--socket', type=Path, required=True)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--library', type=Path, default=playback.DEFAULT_LIBRARY)
    parser.add_argument('--log', type=Path, required=True)
    parser.add_argument('--anchor', type=float, nargs=3, default=(0., 0., 5.))
    parser.add_argument('--cg-model', type=float, nargs=3)
    args = parser.parse_args(argv)
    log = None
    listener = None
    socket_path = None
    owned_socket = False
    manifest_path = None
    manifest = {}
    status, error, responses = 'failed', None, 0
    try:
        workspace = playback.assert_workspace()
        check_abi()
        socket_path = local_path(args.socket, 'socket')
        log_path = local_path(args.log, '日志')
        manifest_path = local_path(log_path.with_suffix('.manifest.json'), '清单')
        if len(str(socket_path).encode()) > 107:
            raise ValueError('Unix socket 路径超过 107 字节，请缩短独立运行目录名')
        if len({socket_path, log_path, manifest_path}) != 3:
            raise ValueError('socket、日志和清单必须使用三个不同路径')
        cg, cg_source = playback.load_cg_model(args.cg_model)
        anchor = playback._vector(args.anchor, '--anchor')
        library, input_path = args.library.resolve(), args.input.resolve()
        manifest = {
            'created_utc': datetime.now(timezone.utc).isoformat(),
            'command': [sys.executable, str(Path(__file__).resolve()), *(argv if argv is not None else sys.argv[1:])],
            'worker': playback._identity(Path(__file__)),
            'conversion': playback._identity(Path(playback.__file__)),
            'library': playback._identity(library), 'input': playback._identity(input_path),
            'generated_sources': playback._source_metadata(playback.G2_ROOT / 'wind_current'),
            'adapter': playback._identity(playback.G2_ROOT / 'cj_g2_adapter.c'),
            'workspace': playback._workspace_manifest(workspace), 'socket': str(socket_path),
            'cg_model_flu_m': cg.tolist(), 'cg_source': cg_source, 'anchor_enu_m': anchor.tolist(),
            'protocol': 'request little-endian int64 start_ns,end_ns; response native little-endian CJKinematicsFrame',
            'frame_bytes': ct.sizeof(Frame), 'state_bytes': ct.sizeof(State), 'abi_version': 1,
            'sample_clock': 'cj_g2_sample_time', 'step_ns': 1000000,
            'initialization': 'one generated initialize; no seed; one process per aircraft',
        }
        log_path.parent.mkdir(parents=True, exist_ok=True)
        socket_path.parent.mkdir(parents=True, exist_ok=True)
        log = log_path.open('x', encoding='utf-8')

        def emit(record):
            log.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + '\n')
            log.flush()

        plant = Plant(library, input_path, cg, anchor, emit)
        listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        listener.bind(str(socket_path))
        owned_socket = True
        listener.listen(1)
        emit({'event': 'started', 'frame_bytes': ct.sizeof(Frame), 'max_ns': plant.max_ns,
              'trajectory_columns': playback.TRAJECTORY_COLUMNS, 'anchor_enu_m': anchor.tolist()})
        # 只接受一次连接；暂停时阻塞等待，不自行推进模型。
        with listener.accept()[0] as connection:
            listener.close()
            listener = None
            while True:
                request = read_request(connection)
                if request is None:
                    break
                start, end = request
                seq = responses + 1
                emit({'event': 'request', 'seq': seq, 'start_ns': start, 'end_ns': end})
                frame = plant.frame(seq, start, end)
                connection.sendall(bytes(frame))
                responses += 1
                emit({'event': 'response', 'seq': seq, 'start_ns': start, 'end_ns': end,
                      'start': state_values(frame.start), 'end': state_values(frame.end)})
        status = 'closed'
        emit({'event': 'closed', 'status': status, 'responses': responses})
    except Exception as failure:
        error = str(failure)
        print(f'CJ worker 失败：{error}', file=sys.stderr)
        if log is not None:
            log.write(json.dumps({'event': 'closed', 'status': 'failed', 'error': error,
                                  'responses': responses}, ensure_ascii=False) + '\n')
            log.flush()
    finally:
        if listener is not None:
            listener.close()
        if owned_socket:
            socket_path.unlink(missing_ok=True)
        if log is not None:
            log.close()
            manifest.update(status=status, error=error, responses=responses,
                            raw_log=playback._identity(log_path))
            with manifest_path.open('x', encoding='utf-8') as output:
                json.dump(manifest, output, ensure_ascii=False, indent=2, allow_nan=False)
                output.write('\n')
    return 0 if status == 'closed' else 1


def _interrupted(signum, frame):
    raise InterruptedError(f'收到信号 {signum}，停止模型并关闭连接')


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, _interrupted)
    signal.signal(signal.SIGINT, _interrupted)
    raise SystemExit(main())
