#!/usr/bin/env python3
"""用独立 PX4 实例验证艾晟/捷联原始 UDP→uORB，不启动仿真或飞行模块。"""
import os
from pathlib import Path
import re
import signal
import socket
import struct
import subprocess
import tempfile
import time
import unittest


REPOSITORY = Path(__file__).resolve().parents[4]
BIN = REPOSITORY / 'build/px4_sitl_default/bin'


def packet(gate_x):
    raw = bytearray(104)
    raw[:5] = bytes((0x55, 0xAA, 0x68, 2, 0xA5))
    for offset, value in ((5, -12345), (7, 2345), (9, gate_x), (11, 654),
                          (13, -123), (15, 456), (17, -789), (19, 1234),
                          (22, -1500), (24, 1750)):
        struct.pack_into('<h', raw, offset, value)
    raw[21] = 201
    raw[26:28] = bytes((0x5A, 1))
    for index, values in enumerate(((1, 25, 1161234567, 401234567, 1234),
                                    (2, 50, -1222345678, -355555555, 2345),
                                    (3, 75, 2147483647, -2147483648, 3456),
                                    (5, 99, -1, 0, 4567))):
        offset = 28 + index * 12
        raw[offset:offset + 2] = bytes(values[:2])
        struct.pack_into('<iiH', raw, offset + 2, *values[2:])
    raw[76] = 0x9D
    struct.pack_into('<HHhhh', raw, 77, 640, 480, -4567, 1234, -2222)
    raw[87] = 4
    struct.pack_into('<H', raw, 88, 3210)
    raw[90] = 0x21
    struct.pack_into('<hhH', raw, 91, -1122, 3344, 27890)
    raw[97:99] = bytes((8, 2))
    struct.pack_into('<I', raw, 99, 0xFEDCBA98)
    raw[103] = sum(raw[3:103]) & 0xFF
    return bytes(raw)


@unittest.skipUnless((BIN / 'px4-aisheng_udp_bridge').exists(),
                     '请先运行 make px4_sitl_default')
class SitlUdpTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='px4-aisheng-udp-')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.processes = []
        self.addCleanup(self.stop_processes)
        startup = self.root / 'startup.sh'
        startup.write_text('#!/bin/sh\nexit 0\n')
        self.instances = []
        self.ports = []
        self.logs = []
        reservations = []
        self.addCleanup(lambda: [sock.close() for sock in reservations])

        for _ in range(2):
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(('127.0.0.1', 0))
            reservations.append(sock)
            self.ports.append(sock.getsockname()[1])

        candidate = 200 + os.getpid() % 10000

        for index in range(2):
            while Path(f'/tmp/px4_lock-{candidate}').exists():
                candidate += 1

            instance = candidate
            candidate += 1
            self.instances.append(instance)
            work = self.root / str(instance)
            work.mkdir()
            log = self.root / f'{instance}.log'
            self.logs.append(log)

            with log.open('w') as output:
                process = subprocess.Popen(
                    [str(BIN / 'px4'), '-d', '-i', str(instance), '-w', str(work),
                     '-s', str(startup)], stdin=subprocess.DEVNULL,
                    stdout=output, stderr=subprocess.STDOUT)

            self.processes.append(process)
            self.wait_for(lambda: 'Startup script returned successfully' in log.read_text(),
                          'PX4 启动未完成')
            reservations[index].close()
            self.command(index, 'aisheng_udp_bridge', 'start', '-p', str(self.ports[index]))
            self.wait_for(lambda: f'艾晟原始遥测接收已就绪 UDP 0.0.0.0:{self.ports[index]}' in log.read_text(),
                          '艾晟 UDP 桥未就绪')

    def stop_processes(self):
        for process in self.processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)

                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=5)

    def wait_for(self, predicate, message):
        deadline = time.monotonic() + 5

        while time.monotonic() < deadline:
            if predicate():
                return

            self.assertTrue(all(process.poll() is None for process in self.processes),
                            '\n'.join(log.read_text() for log in self.logs))
            time.sleep(0.02)

        self.fail(message + '\n' + '\n'.join(log.read_text() for log in self.logs))

    def command(self, index, module, *args):
        result = subprocess.run(
            [str(BIN / f'px4-{module}'), '--instance', str(self.instances[index]), *args],
            stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return result.stdout

    def counters(self, index):
        status = self.command(index, 'aisheng_udp_bridge', 'status')
        return {key: int(value) for key, value in re.findall(
            r'(接收|有效|解析错误|超长|发布)=(\d+)', status)}

    def send(self, index, payload):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.sendto(payload, ('127.0.0.1', self.ports[index]))

    def snapshot(self, index):
        return self.command(index, 'listener', 'dyt_aisheng_telemetry')

    def test_udp_publication_isolation_rejection_and_port_ownership(self):
        for index in range(2):
            self.assertIn('never published', self.snapshot(index))
            self.assertEqual(self.counters(index)['接收'], 0)

            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                with self.assertRaises(OSError):
                    probe.bind(('0.0.0.0', self.ports[index]))

        self.send(0, packet(321))
        self.wait_for(lambda: self.counters(0).get('发布') == 1, '未收到首机 uORB')
        snapshot = self.snapshot(0)
        for expected in ('self_check: 2', 'pitch_angle: -123.45000', 'gate_x: 321',
                         'pitch_los_rate: -15.00000', 'tracking_gate_w: 640',
                         'device_timestamp: 4275878552'):
            self.assertIn(expected, snapshot)
        self.assertNotIn('los_omega_', snapshot)
        self.assertIn('never published', self.snapshot(1))
        self.assertIn('never published', self.command(0, 'listener', 'dyt_zhongke_telemetry'))

        valid = packet(321)
        wrong_header = bytes((0x54,)) + valid[1:]
        wrong_checksum = bytearray(valid)
        wrong_checksum[50] ^= 1
        for invalid in (b'{}', wrong_header, bytes(wrong_checksum), valid[:-1], valid + b'\0'):
            self.send(0, invalid)

        self.wait_for(lambda: self.counters(0).get('接收') == 6, '错误包计数未更新')
        self.assertEqual(self.counters(0),
                         {'接收': 6, '有效': 1, '解析错误': 4, '超长': 1, '发布': 1})
        self.assertIn('gate_x: 321', self.snapshot(0))

        self.send(1, packet(-432))
        self.wait_for(lambda: self.counters(1).get('发布') == 1, '未收到第二架 uORB')
        self.assertIn('gate_x: -432', self.snapshot(1))
        self.assertIn('gate_x: 321', self.snapshot(0))
        self.assertEqual(self.counters(0)['发布'], 1)

        self.command(0, 'aisheng_udp_bridge', 'stop')

        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(('0.0.0.0', self.ports[0]))


if __name__ == '__main__':
    unittest.main()
