"""真实库独立子进程测试：请求驱动、精确子步、参考端点、断链和越界。"""
from contextlib import contextmanager
import ctypes as ct
import csv
import json
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import cj_worker as worker
import cj_playback as playback


def receive(connection, count):
    data = bytearray()
    while len(data) < count:
        chunk = connection.recv(count - len(data))
        if not chunk:
            raise AssertionError(f'响应短读 {len(data)}/{count}')
        data.extend(chunk)
    return bytes(data)


def records(path):
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text().splitlines()]


@contextmanager
def process(input_path):
    playback.LOCAL_ROOT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='w', dir=playback.LOCAL_ROOT) as directory:
        root = Path(directory)
        sock, log = root / 's', root / 'raw.jsonl'
        command = [sys.executable, '-B', str(ROOT / 'cj_worker.py'), '--socket', str(sock),
                   '--log', str(log), '--input', str(input_path),
                   '--library', str(playback.DEFAULT_LIBRARY)]
        child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            deadline = time.monotonic() + 20
            while not any(row['event'] == 'started' for row in records(log)):
                if child.poll() is not None:
                    raise AssertionError(child.communicate())
                if time.monotonic() > deadline:
                    raise AssertionError('worker 启动超时')
                time.sleep(.01)
            yield child, sock, log
        finally:
            if child.poll() is None:
                child.terminate()
            child.communicate(timeout=10)


class WorkerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        playback.assert_workspace()
        cls.cg, _ = playback.load_cg_model()
        cls.source = playback.G2_ROOT / 'wind_current'
        cls.expected = {
            name: playback.convert_rows(playback.read_reference(
                cls.source / f'{name}_reference_baseline.csv'), cls.cg)
            for name in ('zero', 'wind')
        }

    def test_native_frame_layout(self):
        worker.check_abi()
        self.assertEqual(ct.sizeof(worker.State), 152)
        self.assertEqual(ct.sizeof(worker.Frame), 336)
        frame = worker.Frame(1, 336, 7, 1000000, 4000000)
        self.assertEqual(bytes(frame)[:32], struct.pack('<IIQqq', 1, 336, 7, 1000000, 4000000))

    def test_real_library_1ms_4ms_zero_and_wind_reference(self):
        # 每例均为新进程，验证同一库的全局状态不会跨飞机混用。
        for name, input_name in [('zero', 'g2_reference_input.csv'), ('wind', 'g2_wind_input.csv')]:
            for dt in (1000000, 4000000):
                with self.subTest(case=name, dt=dt), process(self.source / input_name) as (child, sock, log):
                    self.assertFalse(any(row['event'] == 'sample' for row in records(log)))
                    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
                        connection.settimeout(5)
                        connection.connect(str(sock))
                        expected = self.expected[name]
                        for seq, start in enumerate(range(0, 2000000000, dt), 1):
                            end = start + dt
                            request = struct.pack('<qq', start, end)
                            # 首包拆开发，证明 SOCK_STREAM 不依赖单次 recv 获得整帧。
                            if seq == 1:
                                connection.sendall(request[:7])
                                connection.sendall(request[7:])
                            else:
                                connection.sendall(request)
                            frame = worker.Frame.from_buffer_copy(receive(connection, 336))
                            self.assertEqual((frame.abi_version, frame.struct_size, frame.seq,
                                              frame.start_ns, frame.end_ns), (1, 336, seq, start, end))
                            np.testing.assert_allclose(worker.state_values(frame.start),
                                expected[start // 1000000, 1:], rtol=0, atol=5e-11)
                            np.testing.assert_allclose(worker.state_values(frame.end),
                                expected[end // 1000000, 1:], rtol=0, atol=5e-11)
                    stdout, stderr = child.communicate(timeout=10)
                    self.assertEqual(child.returncode, 0, stdout + stderr)
                    rows = records(log)
                    samples = [row for row in rows if row['event'] == 'sample']
                    requests = [row for row in rows if row['event'] == 'request']
                    responses = [row for row in rows if row['event'] == 'response']
                    self.assertEqual(len(samples), 2001)
                    self.assertEqual(len(requests), 2000000000 // dt)
                    self.assertEqual(len(responses), len(requests))
                    np.testing.assert_allclose([row['sample_time_s'] for row in samples],
                                               np.arange(2001) * .001, rtol=0, atol=1e-10)
                    self.assertEqual([row['index'] for row in samples], list(range(2001)))
                    self.assertTrue(all(len(row['output']) == 75 and len(row['input']) == 23 for row in samples))
                    self.assertEqual(samples[0]['request_seq'], 1)
                    self.assertEqual(samples[-1]['request_seq'], len(requests))
                    manifest = json.loads(log.with_suffix('.manifest.json').read_text())
                    self.assertEqual(manifest['responses'], len(requests))
                    self.assertEqual(manifest['status'], 'closed')
                    for key in ('library', 'input', 'worker', 'conversion', 'adapter', 'raw_log'):
                        self.assertEqual(len(manifest[key]['sha256']), 64)
                    self.assertTrue(manifest['generated_sources'])
                    self.assertFalse(sock.exists())

    def test_bounds_stale_request_and_partial_disconnect_fail_closed(self):
        with tempfile.TemporaryDirectory(prefix='wi', dir=playback.LOCAL_ROOT) as directory:
            short = Path(directory) / 'input.csv'
            with (self.source / 'g2_wind_input.csv').open() as source:
                rows = list(csv.reader(source))[:3]  # t=0 和 1ms，禁止外推到 2ms。
            with short.open('x', newline='') as output:
                csv.writer(output).writerows(rows)
            for mode in ('bounds', 'stale', 'partial'):
                with self.subTest(mode=mode), process(short) as (child, sock, log):
                    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
                        connection.settimeout(5)
                        connection.connect(str(sock))
                        if mode == 'partial':
                            connection.sendall(b'\x00')
                            connection.shutdown(socket.SHUT_WR)
                        else:
                            connection.sendall(struct.pack('<qq', 0, 1000000))
                            receive(connection, 336)
                            invalid = (1000000, 2000000) if mode == 'bounds' else (0, 1000000)
                            connection.sendall(struct.pack('<qq', *invalid))
                        self.assertEqual(connection.recv(336), b'')
                    stdout, stderr = child.communicate(timeout=10)
                    self.assertEqual(child.returncode, 1, stdout + stderr)
                    saved = records(log)
                    self.assertEqual(saved[-1]['status'], 'failed')
                    self.assertEqual(len([row for row in saved if row['event'] == 'response']),
                                     0 if mode == 'partial' else 1)
                    self.assertEqual(len([row for row in saved if row['event'] == 'sample']),
                                     0 if mode == 'partial' else 2)
                    self.assertEqual(json.loads(log.with_suffix('.manifest.json').read_text())['status'], 'failed')
                    self.assertFalse(sock.exists())


if __name__ == '__main__':
    unittest.main()
