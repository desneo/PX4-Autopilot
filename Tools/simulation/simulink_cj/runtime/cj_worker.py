#!/usr/bin/env python3
"""正式每机CJ进程：实时环境请求、UDP飞控、1ms子步及运动学端点。"""
from __future__ import annotations

import argparse
import configparser
import ctypes as ct
import hashlib
import json
from pathlib import Path
import select
import signal
import socket
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

try:
    from . import environment as env_api
    from .hil import HilUdp, HilSynthesizer, RigidBodyState, SensorExtrinsics
    from .model import Plant, STEP_NS, inspect_model
    from .navigation import initial_navigation, cg_position_enu, trajectory
except ImportError:
    import environment as env_api
    from hil import HilUdp, HilSynthesizer, RigidBodyState, SensorExtrinsics
    from model import Plant, STEP_NS, inspect_model
    from navigation import initial_navigation, cg_position_enu, trajectory


class State(ct.Structure):
    _fields_ = [('p', ct.c_double * 3), ('q', ct.c_double * 4), ('v', ct.c_double * 3),
                ('w', ct.c_double * 3), ('a', ct.c_double * 3), ('alpha', ct.c_double * 3)]


class Frame(ct.Structure):
    _fields_ = [('abi_version', ct.c_uint32), ('struct_size', ct.c_uint32), ('seq', ct.c_uint64),
                ('start_ns', ct.c_int64), ('end_ns', ct.c_int64), ('start', State), ('end', State)]


def as_state(values):
    state, offset = State(), 1
    for name, kind in State._fields_:
        setattr(state, name, kind(*values[offset:offset + kind._length_]))
        offset += kind._length_
    return state


def receive_request(connection):
    """暂停允许无限等待下一完整请求；半包不会被解释成旧16字节协议。"""
    data = bytearray()
    while len(data) < env_api.ENV_WIRE.size:
        try:
            part = connection.recv(env_api.ENV_WIRE.size-len(data))
        except socket.timeout:
            continue
        if not part:
            if data:
                raise RuntimeError('Gazebo环境请求在半包处断开')
            return None
        data.extend(part)
    return env_api.decode_environment_frame(data)


def values(config, section, key, default=None):
    value = config.get(section, key, fallback=default)
    if value is None:
        raise ValueError(f'配置缺少[{section}] {key}')
    return env_api.vector(value.replace(',', ' ').split(), name=key)


class Worker:
    def __init__(self, config, emit, terrain_query, udp, plant):
        self.emit, self.query, self.udp, self.plant = emit, terrain_query, udp, plant
        self.cg = values(config, 'model', 'cg_flu_m')
        self.ground_reference_flu = values(config, 'model', 'ground_reference_flu_m')
        delta = tuple(self.ground_reference_flu[i]-self.cg[i] for i in range(3))
        self.ground_reference_frd = (delta[0], -delta[1], -delta[2])
        imu = values(config, 'model', 'sensor_flu_m', '0 0 0.015')
        gps = values(config, 'model', 'gps_flu_m', ' '.join(map(str, imu)))
        self.extrinsics = SensorExtrinsics.from_model_flu(self.cg, imu, gps)
        self.bootstrap_ns = int(config.getfloat('hil', 'bootstrap_timeout_s', fallback=10.)*1e9)
        self.control_wait_s = config.getfloat('hil', 'control_wait_s', fallback=.02)
        if self.bootstrap_ns <= 0 or not 0 <= self.control_wait_s <= .1:
            raise ValueError('bootstrap_timeout_s须为正，control_wait_s须在0..0.1')
        world_path = Path(config.get('environment', 'world_path'))
        self.static_worldmeta = env_api.world_metadata(ET.parse(world_path).getroot())
        self.gps_period_ns = self.period(config, 'gps_period_s', .02)
        self.truth_period_ns = self.period(config, 'truth_period_s', .02)
        self.heartbeat_period_ns = self.period(config, 'heartbeat_period_s', 1.)
        self.hil_options = {'gps_eph_m': config.getfloat('hil', 'gps_eph_m', fallback=.5),
                            'gps_epv_m': config.getfloat('hil', 'gps_epv_m', fallback=.8),
                            'satellites_visible': config.getint('hil', 'satellites_visible', fallback=12),
                            'baro_noise_stddev_pa': config.getfloat('hil', 'baro_noise_stddev_pa', fallback=1.),
                            'mag_noise_stddev_gauss': config.getfloat('hil', 'mag_noise_stddev_gauss', fallback=.0001),
                            'noise_seed': config.getint('hil', 'baro_noise_seed_base', fallback=17041)
                                          + config.getint('instance', 'index', fallback=0)}
        self.seq, self.output, self.synth, self.previous_q = 0, None, None, None
        self.held_motors = (0., 0., 0., 0.)
        self.last_gps_ns, self.last_heartbeat_ns = -1_000_000_000, -1_000_000_000
        self.last_truth_ns = -1_000_000_000

    @staticmethod
    def period(config, key, default):
        value = config.getfloat('hil', key, fallback=default)
        if not np.isfinite(value) or value < .001:
            raise ValueError(f'{key}须为至少1ms的有限正数')
        return round(value*1e9)

    def send_hil(self, stamp_ns, environment):
        state = RigidBodyState.from_output(self.output)
        # 同一仿真时钟；不因墙钟等待/暂停构造额外的传感器样本。
        stamp_us = stamp_ns // 1000
        sensor = self.synth.sensor(stamp_us, state, environment)
        wire = self.udp.send(sensor)
        if stamp_ns-self.last_gps_ns >= self.gps_period_ns:
            self.udp.send(self.synth.gps(stamp_us, state))
            self.last_gps_ns = stamp_ns
        if stamp_ns-self.last_truth_ns >= self.truth_period_ns:
            self.udp.send(self.synth.truth(stamp_us, state, environment))
            self.last_truth_ns = stamp_ns
        if stamp_ns-self.last_heartbeat_ns >= self.heartbeat_period_ns:
            self.udp.handshake()
            self.last_heartbeat_ns = stamp_ns
        # 同时保留量化前测量及实际MAVLink字节，便于复核浮点编码和随机测量。
        return {'measurement': sensor.to_dict(),
                'datagram_hex': wire.hex() if isinstance(wire, bytes) else None}

    def controls(self, now_ns):
        now_s = now_ns / 1e9
        self.udp.receive(now_s)
        # 给标准SITL锁步线程一个有界调度窗口；包不是本步完成ACK，不据时间戳强造屏障。
        if self.control_wait_s:
            ready, _, _ = select.select([self.udp.socket], [], [], self.control_wait_s)
            if ready:
                self.udp.receive(now_s)
        if self.udp.last_receive_s is None and now_ns > self.bootstrap_ns:
            raise RuntimeError('PX4自举超时：未收到执行器输出')
        return self.udp.controls(now_s, allow_bootstrap=now_ns <= self.bootstrap_ns)

    def frame(self, request):
        if (request.seq != self.seq+1 or request.start_ns != self.plant.time_ns or
                request.end_ns % STEP_NS or request.start_ns % STEP_NS or
                request.end_ns-request.start_ns > 100*STEP_NS):
            raise ValueError('Gazebo请求序号/时间不连续或超出1ms子步范围')
        if self.output is None:
            if request.start_ns != 0:
                raise ValueError('首个物理步必须从零开始')
            nav = initial_navigation(request, self.cg)
            cg_world = env_api.ned_to_enu(nav.position_ned_m)
            environment, ground_reference = env_api.ground_reference_environment(
                request.worldmeta, cg_world, nav.quaternion_wxyz, self.ground_reference_frd, self.query)
            self.output = self.plant.initialize(nav, (0, 0, 0, 0), environment)
            restored = trajectory(self.output, 0, self.cg)
            if (not np.allclose(restored[1:4], request.base_position_enu, rtol=0, atol=1e-8) or
                    abs(abs(np.dot(restored[4:8], request.base_quaternion_wxyz))-1.) > 1e-9 or
                    abs(abs(np.dot([self.output[f'state.q[{i}]'] for i in range(1,5)],
                                   nav.quaternion_wxyz))-1.) > 1e-9 or
                    not np.allclose(restored[8:11], request.base_linear_velocity_enu, rtol=0, atol=1e-8) or
                    not np.allclose(restored[11:14], request.base_angular_velocity_enu, rtol=0, atol=1e-8)):
                raise RuntimeError('CJ初始输出未对齐实际Gazebo基座；检查NavInit端口与四元数方向，禁止瞬移纠偏')
            magnetic_enu = self.static_worldmeta['magnetic_enu_tesla']
            magnetic_ned = tuple(x*1e4 for x in env_api.enu_to_ned(magnetic_enu))
            self.synth = HilSynthesizer(nav, magnetic_ned, self.extrinsics, **self.hil_options)
            self.udp.handshake()
            self.emit({'event': '模型初始化', 'nav_init': nav.to_dict(), 'environment': environment.to_dict(),
                       'ground_reference': ground_reference, 'nominal_support_base_flu_m': self.ground_reference_flu,
                       'sensor_configuration': {**self.hil_options, 'mag_noise_seed': self.synth.mag_noise_seed}})
        else:
            environment, ground_reference = env_api.ground_reference_environment(
                request.worldmeta, cg_position_enu(self.output),
                tuple(self.output[f'state.q[{i}]'] for i in range(1, 5)),
                self.ground_reference_frd, self.query)
            self.output = self.plant.evaluate(self.held_motors, environment)
        hil_sensor = self.send_hil(request.start_ns, environment)
        motors = self.controls(request.start_ns)
        # t=0 initialize已提交安全零输入，首物理区间保持该输入。
        if request.start_ns == 0:
            motors = (0., 0., 0., 0.)
        self.output = self.plant.prepare(motors, environment)
        start = trajectory(self.output, request.start_ns, self.cg)
        while self.plant.time_ns < request.end_ns:
            self.output = self.plant.advance(motors, environment)
        end = trajectory(self.output, request.end_ns, self.cg)
        if np.dot(start[4:8], end[4:8]) < 0:
            end[4:8] *= -1
        if self.previous_q is not None and np.dot(start[4:8], self.previous_q) < 0:
            start[4:8] *= -1
            end[4:8] *= -1
        self.previous_q = end[4:8].copy()
        self.held_motors = motors
        self.seq = request.seq
        self.emit({'event': '物理步', 'seq': self.seq, 'start_ns': request.start_ns, 'end_ns': request.end_ns,
                   'environment_time_ns': request.environment_time_ns, 'environment': environment.to_dict(),
                   'ground_reference': ground_reference,
                   'hil_sensor': hil_sensor,
                   'motors': motors, 'actuator_time_usec': self.udp.last_actuator_timestamp,
                   'output': self.output, 'base_start': start.tolist(), 'base_end': end.tolist()})
        return Frame(1, ct.sizeof(Frame), request.seq, request.start_ns, request.end_ns,
                     as_state(start), as_state(end))


def _stop(_signal, _frame):
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--instance-config', type=Path, required=True)
    args = parser.parse_args(argv)
    config = configparser.ConfigParser(interpolation=None)
    if not config.read(args.instance_config, encoding='utf-8'):
        parser.error('无法读取逐机配置')
    listener = udp = log = None
    socket_path = ready_path = None
    socket_identity = None
    status = 1
    try:
        if sys.byteorder != 'little' or ct.sizeof(Frame) != 336:
            raise RuntimeError('运行环境不满足little-endian 336B运动学帧ABI')
        library = Path(config.get('model', 'library')).resolve(strict=True)
        metadata = inspect_model(library)
        world_path = Path(config.get('environment', 'world_path')).resolve(strict=True)
        terrain = env_api.TerrainCache.from_world(world_path)
        socket_path = Path(config.get('instance', 'socket'))
        log_path = Path(config.get('instance', 'log'))
        ready_path = Path(config.get('instance', 'ready_file'))
        if len(str(socket_path).encode()) > 107:
            raise ValueError('Unix socket路径超过107字节')
        if len({socket_path.resolve(), log_path.resolve(), ready_path.resolve()}) != 3:
            raise ValueError('socket、日志和ready文件必须使用不同路径')
        if any(path.exists() or path.is_symlink() for path in (socket_path, log_path, ready_path)):
            raise FileExistsError('逐机运行文件已存在；禁止覆盖或删除别的实例')
        log = log_path.open('x', encoding='utf-8')

        def emit(record):
            log.write(json.dumps(record, ensure_ascii=False, allow_nan=False)+'\n')
            log.flush()

        udp = HilUdp((config.get('instance', 'udp_host', fallback='127.0.0.1'), config.getint('instance', 'udp_port')),
                     (config.get('instance', 'px4_host', fallback='127.0.0.1'), config.getint('instance', 'px4_port')),
                     config.getint('instance', 'index')+1,
                     actuator_timeout_s=config.getfloat('hil', 'actuator_timeout_s', fallback=1.),
                     system_id=config.getint('hil', 'system_id', fallback=255),
                     component_id=config.getint('hil', 'component_id', fallback=51))
        plant = Plant(library)
        worker = Worker(config, emit, terrain.height, udp, plant)
        listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        listener.bind(str(socket_path))
        stat = socket_path.lstat()
        socket_identity = (stat.st_dev, stat.st_ino)
        listener.listen(1)
        listener.settimeout(.5)
        signal.signal(signal.SIGTERM, _stop)
        signal.signal(signal.SIGINT, _stop)
        udp.handshake()
        emit({'event': '等待Gazebo', 'model': metadata, 'library_sha256': hashlib.sha256(library.read_bytes()).hexdigest(),
              'config': str(args.instance_config.resolve()), 'world_path': str(world_path),
              'udp_local': udp.local_address, 'udp_peer': udp.peer})
        with ready_path.open('x', encoding='utf-8') as ready:
            json.dump({'status': 'ready', 'socket': str(socket_path), 'model': metadata}, ready)
        connection = None
        while connection is None:
            try:
                connection, _ = listener.accept()
            except socket.timeout:
                continue
        with connection:
            connection.settimeout(.5)
            while True:
                request = receive_request(connection)
                if request is None:
                    break
                connection.sendall(bytes(worker.frame(request)))
        emit({'event': '正常结束', 'responses': worker.seq, 'model_time_ns': plant.time_ns})
        status = 0
    except KeyboardInterrupt:
        status = 0
        if log is not None:
            log.write(json.dumps({'event': '收到停止信号'}, ensure_ascii=False)+'\n')
    except Exception as error:
        print(f'CJ实时进程失败：{error}', file=sys.stderr)
        if log is not None:
            log.write(json.dumps({'event': '运行失败', 'error': str(error)}, ensure_ascii=False)+'\n')
    finally:
        if listener is not None:
            listener.close()
        if udp is not None:
            udp.close()
        if socket_identity is not None:
            try:
                stat = socket_path.lstat()
                if (stat.st_dev, stat.st_ino) == socket_identity:
                    socket_path.unlink()
            except FileNotFoundError:
                pass
        if log is not None:
            log.close()
    return status


if __name__ == '__main__':
    raise SystemExit(main())
