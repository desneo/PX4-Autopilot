#!/usr/bin/env python3
"""真实 CJ/PX4/Gazebo 隔离联调；默认未解锁，仅 --flight 执行单机起降。"""
from __future__ import annotations
import argparse
import configparser
import fcntl
import hashlib
import json
import math
import os
import re
from pathlib import Path
import signal
import socket
import sys
import time
import uuid
import xml.etree.ElementTree as ET

RUNTIME = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RUNTIME))
import launcher
from lifecycle import Registry, identity_matches, write_json
from prepare_runtime_world import prepare_runtime_world, set_text


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--library', type=Path, required=True, help='明确指定新 ABI2 模型；无旧库回退')
    p.add_argument('--config', type=Path, default=RUNTIME/'config.ini')
    p.add_argument('--backend', type=Path)
    p.add_argument('--driver', type=Path)
    p.add_argument('--environment-plugin', type=Path)
    p.add_argument('--gimbal-plugin', type=Path)
    p.add_argument('--name', default='closed_loop_'+time.strftime('%Y%m%d_%H%M%S'))
    p.add_argument('--count', type=int, choices=(1, 2), default=1)
    p.add_argument('--step', type=float, choices=(.001, .004), default=.004)
    p.add_argument('--duration', type=float, default=12., help='未解锁模式仿真时长，秒')
    p.add_argument('--wall-timeout', type=float, default=240., help='整个联调的墙钟硬上限，秒')
    p.add_argument('--height', type=float, default=.5, help='初始 base ENU 高度，地面为0')
    p.add_argument('--port-base', type=int, default=31000, help='HIL=base+i，worker=base+100+i，遥测=base+2000+10i/再+1')
    p.add_argument('--flight', action='store_true', help='仅单机：正常检查后 arm/takeoff/hover/land')
    p.add_argument('--management-check', action='store_true', help='仅双机未解锁：暂停/恢复及单worker失效监督')
    p.add_argument('--hover-seconds', type=float, default=5.)
    return p


def preflight(args):
    if not args.name or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in args.name):
        raise ValueError('name只能含字母、数字、下划线和减号')
    if args.management_check and (args.flight or args.count != 2):
        raise ValueError('management-check仅允许双机未解锁，不与flight混用')
    if args.flight and args.count != 1:
        raise ValueError('自主起降只支持单机；双机仅未解锁链路联调')
    for name in ('duration', 'wall_timeout', 'height', 'hover_seconds'):
        if not math.isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            raise ValueError(name+'必须为正有限数')
    config, paths = launcher.load_config(args.config)
    workspace = launcher.assert_workspace(px4_root=launcher.PX4_ROOT, assets_root=paths['assets_root'])
    paths['library'] = args.library.resolve(strict=True)
    from model import inspect_model
    metadata = inspect_model(paths['library'])  # 先拒绝旧库，不创建目录或进程。
    for key in ('backend', 'driver'):
        paths[key] = (getattr(args, key) or paths[key]).resolve(strict=True)
    paths['environment'] = (args.environment_plugin or paths['driver'].parent/'libcj-gazebo-environment.so').resolve(strict=True)
    paths['gimbal'] = (args.gimbal_plugin or RUNTIME.parent/'kinematic/_local/build_gimbals/aisheng-d75/lib/libgz-aisheng-d75-controller.so').resolve(strict=True)
    for key in ('px4_bin', 'backend', 'driver', 'environment', 'gimbal'):
        if not paths[key].is_file():
            raise ValueError('缺少文件：'+str(paths[key]))
    if not paths['px4_etc'].is_dir():
        raise ValueError('缺少已构建PX4 etc')
    for binary in ('px4-commander', 'px4-listener'):
        if not os.access(paths['px4_bin'].parent/binary, os.X_OK):
            raise ValueError('缺少已构建模块：'+binary)
    if launcher.shutil.which('gz') is None:
        raise ValueError('缺少gz')
    # 只查自己的实例锁；绝不删除socket、终止冲突实例或扫描后发送信号。
    for instance in range(27, 27+args.count):
        lock = Path(f'/tmp/px4_lock-{instance}')
        if lock.exists():
            with lock.open('r+') as handle:
                try:
                    fcntl.lockf(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError as error:
                    raise RuntimeError(f'实例{instance}已被使用，未操作该进程') from error
                finally:
                    fcntl.lockf(handle, fcntl.LOCK_UN)
    ports = [port for i in range(args.count) for port in
             (args.port_base+i, args.port_base+100+i, args.port_base+2000+10*i, args.port_base+2001+10*i)]
    if len(set(ports)) != len(ports) or any(not 1024 <= p <= 65535 for p in ports):
        raise ValueError('专属UDP端口范围无效')
    for port in ports:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(('127.0.0.1', port))
    config.set('network', 'px4_port_base', str(args.port_base))
    config.set('network', 'cj_port_base', str(args.port_base+100))
    config.set('simulation', 'step_s', str(args.step))
    return config, paths, metadata, workspace


DAE = '''<?xml version="1.0"?><COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><unit meter="1" name="meter"/><up_axis>Z_UP</up_axis></asset>
<library_geometries><geometry id="flat"><mesh><source id="xyz"><float_array id="array" count="12">-100 -100 0 100 -100 0 100 100 0 -100 100 0</float_array><technique_common><accessor source="#array" count="4" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source><source id="normals"><float_array id="normal_array" count="12">0 0 1 0 0 1 0 0 1 0 0 1</float_array><technique_common><accessor source="#normal_array" count="4" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source><vertices id="v"><input semantic="POSITION" source="#xyz"/></vertices><triangles count="2"><input semantic="VERTEX" source="#v" offset="0"/><input semantic="NORMAL" source="#normals" offset="1"/><p>0 0 1 1 2 2 0 0 2 2 3 3</p></triangles></mesh></geometry></library_geometries>
<library_visual_scenes><visual_scene id="scene"><node id="ground"><instance_geometry url="#flat"/></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#scene"/></scene></COLLADA>'''


def prepare(args, config, paths, registry):
    run = registry.directory
    worldname = 'cj_closed_loop_'+registry.token[:10]
    sdf = ET.Element('sdf', version='1.10')
    world = ET.SubElement(sdf, 'world', name=worldname)
    set_text(ET.SubElement(world, 'physics', name='physics', type='ignored'), 'max_step_size', args.step)
    for name, filename in (('Physics', 'physics'), ('Sensors', 'sensors')):
        plugin = ET.SubElement(world, 'plugin', name='gz::sim::systems::'+name, filename='gz-sim-'+filename+'-system')
        if name == 'Sensors': set_text(plugin, 'render_engine', 'ogre2')
    set_text(world, 'gravity', '0 0 -9.80665')
    set_text(ET.SubElement(world, 'wind'), 'linear_velocity', '0 0 0')
    atmosphere = ET.SubElement(world, 'atmosphere', type='adiabatic')
    for key, value in (('temperature', 288.15), ('pressure', 101325), ('temperature_gradient', -.0065)):
        set_text(atmosphere, key, value)
    spherical = ET.SubElement(world, 'spherical_coordinates')
    for key, value in (('surface_model', 'EARTH_WGS84'), ('world_frame_orientation', 'ENU'),
                       ('latitude_deg', 32.217857), ('longitude_deg', 119.105877), ('elevation', 4.019969), ('heading_deg', 0)):
        set_text(spherical, key, value)
    mesh_path = run/'flat.dae'
    mesh_path.write_text(DAE, encoding='utf-8')
    tile = ET.SubElement(world, 'model', name='tile_probe')
    set_text(tile, 'static', 'true')
    link = ET.SubElement(tile, 'link', name='terrain')
    for kind in ('collision', 'visual'):
        mesh = ET.SubElement(ET.SubElement(ET.SubElement(link, kind, name='ground'), 'geometry'), 'mesh')
        set_text(mesh, 'uri', mesh_path)
    aircraft, endpoints, generated = [], [], []
    for i in range(args.count):
        directory = run/'generated'/str(i+1)/'rocket_aisheng_d75'
        registry.run(f'generate_{i+1}', [sys.executable, '-B', paths['assets_root']/'assembledmodels/rocket_aisheng_d75/tools/generate_dynamic_model.py',
                     '--output-dir', directory, '--topic-prefix', f'/cj_probe/{registry.token[:10]}/{i+1}/pod'])
        model = ET.parse(directory/'model.sdf').getroot().find('model')
        model.set('name', f'cj_aircraft_{i+1}')
        set_text(model, 'pose', f'{i*5} 0 {args.height} 0 0 0')
        controller = model.find("plugin[@name='two_axis::GimbalController']")
        if controller is None: raise ValueError('D75完整模型缺少控制器')
        controller.set('filename', str(paths['gimbal']))
        world.append(model)
        endpoint = RUNTIME/'_local/sockets'/f'p{registry.token[:10]}_{i+1}.sock'
        if endpoint.exists() or len(str(endpoint).encode()) > 107:
            raise ValueError('socket已存在或路径过长：'+str(endpoint))
        endpoint.parent.mkdir(parents=True, exist_ok=True)
        endpoints.append(endpoint); generated.append(directory)
        aircraft.append({'id': i+1, 'model': model.get('name'), 'generated_model_dir': directory,
                         'source_socket': endpoint, 'log': run/f'states_{i+1}.csv',
                         'observer': run/f'observer_{i+1}.json', 'schema': run/f'schema_{i+1}.json'})
    source = run/'world_source.sdf'
    ET.indent(sdf); ET.ElementTree(sdf).write(source, encoding='utf-8', xml_declaration=True)
    metadata = prepare_runtime_world(source, run/'world.sdf', aircraft, engine_path=paths['backend'],
                driver_path=paths['driver'], environment_plugin_path=paths['environment'],
                step_s=args.step, metadata_path=run/'world_metadata.json')
    from environment import TerrainCache
    terrain = TerrainCache.from_world(run/'world.sdf')
    if len(terrain.triangles) != 2 or terrain.height(0, 0) != 0:
        raise ValueError('真实平地DAE缓存校验失败')
    airframe = launcher.copy_px4_etc(paths['px4_etc'], run/'etc', generated[0], 'rocket_aisheng_d75', metadata['world_meta'])
    # 仅副本保留一条专属遥测链路，避免rc.mavlink高实例14549和默认GCS端口。
    (run/'etc/init.d-posix/px4-rc.mavlink').write_text('''#!/bin/sh
# 独立探针专属端口；不启动默认GCS、camera或gimbal MAVLink链路。
mavlink start -x -u "${CJ_PROBE_MAV_LOCAL}" -r 4000000 -f -m onboard -o "${CJ_PROBE_MAV_REMOTE}" -t 127.0.0.1
mavlink stream -r 10 -s EXTENDED_SYS_STATE -u "${CJ_PROBE_MAV_LOCAL}"
mavlink stream -r 20 -s LOCAL_POSITION_NED -u "${CJ_PROBE_MAV_LOCAL}"
''', encoding='utf-8')
    for i in range(args.count):
        instance_config = run/f'instance_{i+1}.ini'
        launcher.write_instance_config(instance_config, config, paths, metadata, i, endpoints, run)
        values = configparser.ConfigParser(interpolation=None); values.read(instance_config)
        values.set('instance', 'index', str(27+i))
        with instance_config.open('w', encoding='utf-8') as out: values.write(out)
    return worldname, airframe, generated


class Monitor:
    def __init__(self, port, log, system_id):
        from hil import mavlink_dialect
        self.dialect = mavlink_dialect()
        self.decoder = self.dialect.MAVLink(None)
        self.encoder = self.dialect.MAVLink(None, srcSystem=254, srcComponent=190)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(('127.0.0.1', port+1)); self.socket.setblocking(False)
        self.peer = ('127.0.0.1', port)
        self.system_id = system_id
        self.log = log.open('x', encoding='utf-8')
        self.armed = None; self.landed = None; self.last_send = 0.; self.count = 0

    def poll(self):
        now = time.monotonic()
        if now-self.last_send > .5:
            message = self.dialect.MAVLink_heartbeat_message(self.dialect.MAV_TYPE_GCS, self.dialect.MAV_AUTOPILOT_INVALID, 0, 0, self.dialect.MAV_STATE_ACTIVE, 3)
            self.socket.sendto(message.pack(self.encoder), self.peer)
            self.encoder.seq = (self.encoder.seq+1) & 255; self.last_send = now
        for _ in range(256):
            try: data, peer = self.socket.recvfrom(65535)
            except BlockingIOError: break
            if peer != self.peer: continue
            for msg in self.decoder.parse_buffer(data) or []:
                if msg.get_srcSystem() != self.system_id or msg.get_srcComponent() != 1: continue
                self.count += 1
                if msg.get_type() == 'HEARTBEAT': self.armed = bool(msg.base_mode & 128)
                if msg.get_type() == 'EXTENDED_SYS_STATE': self.landed = msg.landed_state
                self.log.write(json.dumps({'wall_mono': now, 'message': msg.to_dict()}, ensure_ascii=False)+'\n')
        self.log.flush()

    def close(self):
        self.socket.close(); self.log.close()


def listener_fields(text):
    """解析listener标量；保留完整原始日志，缺失字段不得默认为健康。"""
    fields = {}
    for line in text.splitlines():
        match = re.match(r'^\s+([A-Za-z0-9_]+):\s*(\S+)', line)
        if not match: continue
        key, value = match.groups()
        if value in ('True', 'False'): fields[key] = value == 'True'
        else:
            try: fields[key] = int(value, 0)
            except ValueError:
                try:
                    number = float(value)
                    fields[key] = number if math.isfinite(number) else value
                except ValueError: fields[key] = value
    return fields


def flight_readiness(snapshot):
    """既等正常解锁预检，也等水平位置/速度；不替代commander的真实检查。"""
    topics = snapshot.get('topics', {})
    status = topics.get('vehicle_status', {}).get('fields', {})
    local = topics.get('vehicle_local_position', {}).get('fields', {})
    checks = {'preflight_checks_pass': status.get('pre_flight_checks_pass', status.get('preflight_checks_pass')) is True,
              'horizontal_position_valid': local.get('xy_valid') is True,
              'horizontal_velocity_valid': local.get('v_xy_valid') is True,
              'gcs_connected': status.get('gcs_connection_lost') is False,
              'not_failsafe': status.get('failsafe') is False}
    return {'ready': all(checks.values()), 'checks': checks}


def management_check(run, registry, env, world, monitors):
    """只向本partition发world/control；停止信号只指向身份匹配的本run worker。"""
    evidence = {'world': world, 'partition': env['GZ_PARTITION'], 'requests': [], 'snapshots': []}
    path = run/'management.json'
    def save(): write_json(path, evidence)
    def observers(): return [json.loads((run/f'observer_{i}.json').read_text()) for i in (1, 2)]
    def workers():
        result = []
        for i in (1, 2):
            with (run/'logs'/f'cj_{i}.jsonl').open('rb') as stream:
                stream.seek(0, 2); stream.seek(max(0, stream.tell()-1024*1024))
                lines = stream.read().splitlines()
            for line in reversed(lines):
                try: row = json.loads(line)
                except (ValueError, UnicodeError): continue
                if row.get('event') == '物理步':
                    result.append({'seq': row['seq'], 'end_ns': row['end_ns']}); break
            else: raise RuntimeError('管理探针缺少worker步进记录')
        return result
    def snap(label):
        value = {'label': label, 'wall_mono': time.monotonic(), 'observers': observers(), 'workers': workers()}
        evidence['snapshots'].append(value); save(); return value
    def wait(predicate, timeout=10.):
        deadline = time.monotonic()+timeout
        while True:
            registry.ensure_alive()
            for monitor in monitors: monitor.poll()
            if any(m.armed is True for m in monitors): raise RuntimeError('管理探针意外armed')
            values = observers()
            if predicate(values): return values
            if time.monotonic() > deadline: raise TimeoutError('管理探针状态等待超时')
            time.sleep(.02)
    def control(paused):
        name = 'management_pause' if paused else 'management_resume'
        command = ['gz', 'service', '-s', f'/world/{world}/control', '--reqtype', 'gz.msgs.WorldControl',
                   '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', 'pause: '+str(paused).lower()]
        request = {'pause': paused, 'wall_mono': time.monotonic(), 'command': command}
        evidence['requests'].append(request); save()
        registry.run(name, command, timeout_s=8, env=env)
        request['response'] = (run/'logs'/f'{name}.log').read_text(errors='replace')
        request['accepted'] = bool(re.search(r'data:\s*true', request['response']))
        save()
        if not request['accepted']: raise RuntimeError('本partition world/control未确认请求')
    control(True)
    wait(lambda values: all(x['paused'] for x in values))
    first = snap('paused_a')
    time.sleep(.2)
    second = snap('paused_b')
    for i in range(2):
        a, b = first['observers'][i], second['observers'][i]
        if not b['paused'] or b['seq'] <= a['seq']: raise RuntimeError('暂停观察器没有独立更新')
        for key in ('sim_time', 'frame_seq', 'native_seq', 'root', 'mount', 'camera', 'sensor_pose', 'joint',
                    'native_pose', 'native_linear', 'native_angular'):
            if a[key] != b[key]: raise RuntimeError('暂停期间状态变化：'+key)
        if first['workers'][i] != second['workers'][i]: raise RuntimeError('暂停期间CJ继续推进')
        if second['workers'][i]['end_ns'] != round(b['sim_time']*1e9): raise RuntimeError('暂停CJ/World时钟不一致')
    evidence['pause_verified'] = True; save()
    control(False)
    wait(lambda values: all(not x['paused'] and x['frame_seq'] > second['observers'][i]['frame_seq'] for i, x in enumerate(values))
         and values[0]['sim_time'] == values[1]['sim_time'])
    snap('resumed_same_world_time')
    values = wait(lambda values: min(x['sim_time'] for x in values) >= 4. and values[0]['sim_time'] == values[1]['sim_time'])
    before = snap('before_worker_loss')
    record = next(x for x in registry.data['processes'] if x['name'] == 'worker_2')
    from lifecycle import process_identity
    evidence['worker_loss'] = {'record': record, 'identity_before': process_identity(record['pid']),
                               'signal': 'SIGTERM', 'wall_mono': time.monotonic()}
    if not identity_matches(record, registry.token): raise RuntimeError('worker身份不匹配，拒绝发送信号')
    save()
    os.kill(record['pid'], signal.SIGTERM)
    deadline = time.monotonic()+5.
    while time.monotonic() < deadline:
        try: registry.ensure_alive()
        except RuntimeError as error:
            evidence['worker_loss'].update(detected_error=str(error), detected_wall_mono=time.monotonic())
            if 'worker_2 意外退出' not in str(error):
                save(); raise RuntimeError('未按预期识别worker_2失效：'+str(error)) from error
            evidence['supervision_verified'] = True; save(); return evidence, values
        time.sleep(.02)
    save(); raise TimeoutError('Registry没有在5秒内识别worker失效')


def execute(args, config, paths, metadata, workspace):
    token = uuid.uuid4().hex
    run = RUNTIME/'_local/closed_loop'/args.name
    run.mkdir(parents=True, exist_ok=False)
    registry = Registry(run, token, 'cj_closed_loop_'+token, timeout_s=2.)
    monitors = []
    report = {'status': 'failed', 'flight_requested': args.flight, 'model': metadata,
              'workspace': {key: {k: str(v) for k, v in value.items()} for key, value in workspace.items()},
              'arguments': {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()},
              'sources': {str(p): sha(p) for p in [Path(__file__), RUNTIME/'cj_worker.py', RUNTIME/'launcher.py',
                         RUNTIME/'prepare_runtime_world.py', RUNTIME/'model.py', *[paths[k] for k in ('library', 'backend', 'driver', 'environment', 'gimbal', 'px4_bin')]]}}
    write_json(run/'run.json', report)
    wall_start = time.monotonic(); commands = 0
    phase = 'prepare'; stamp = None; latest_diagnostics = None
    report['command_history'] = []
    # 启动等待和构建子任务也受统一墙钟上限限制；清理单独有界。
    def expired(_sig, _frame): raise TimeoutError('联调超过墙钟硬上限')
    previous_alarm = signal.signal(signal.SIGALRM, expired)
    signal.setitimer(signal.ITIMER_REAL, args.wall_timeout)
    try:
        snapshots = run/'sources'; snapshots.mkdir()
        for relative in ('probes/run_closed_loop.py', 'cj_worker.py', 'launcher.py', 'lifecycle.py',
                         'prepare_runtime_world.py', 'environment.py', 'model.py', 'hil.py', 'px4-rc.simulink'):
            destination = snapshots/relative; destination.parent.mkdir(parents=True, exist_ok=True)
            launcher.shutil.copyfile(RUNTIME/relative, destination)
        for filename in ('driver.cc', 'include/cj_kinematic.h'):
            destination = snapshots/'kinematic'/filename; destination.parent.mkdir(parents=True, exist_ok=True)
            launcher.shutil.copyfile(RUNTIME.parent/'kinematic'/filename, destination)
        launcher.shutil.copyfile(args.config, snapshots/'runtime_config.ini')
        world, airframe, generated = prepare(args, config, paths, registry)
        env = dict(os.environ, GZ_PARTITION=registry.data['partition'], GZ_IP='127.0.0.1',
                   GZ_SIM_SYSTEM_PLUGIN_PATH=os.pathsep.join(map(str, {paths['driver'].parent, paths['environment'].parent, paths['gimbal'].parent})),
                   GZ_SIM_PHYSICS_ENGINE_PATH=str(paths['backend'].parent),
                   GZ_SIM_RESOURCE_PATH=os.pathsep.join([str(p.parent) for p in generated]+[str(paths['assets_root']/p) for p in ('assembledmodels', 'models/vehicles', 'models/gimbals')]),
                   LD_LIBRARY_PATH=str(paths['driver'].parent)+os.pathsep+os.environ.get('LD_LIBRARY_PATH', ''))
        (run/'server.config').write_text('<server_config><plugins/></server_config>\n')
        env['GZ_SIM_SERVER_CONFIG_PATH'] = str(run/'server.config')
        write_json(run/'environment.json', {k: v for k, v in env.items() if k.startswith(('GZ_', 'PX4_', 'CJ_')) or k == 'LD_LIBRARY_PATH'})
        startup = min(config.getfloat('runtime', 'startup_timeout_s'), args.wall_timeout/2)
        for i in range(args.count):
            monitors.append(Monitor(args.port_base+2000+10*i, run/f'mavlink_{i+1}.jsonl', 28+i))
            registry.spawn(f'worker_{i+1}', [sys.executable, '-B', RUNTIME/'cj_worker.py', '--instance-config', run/f'instance_{i+1}.ini'], env)
        for i in range(args.count): registry.wait_file(run/f'worker_{i+1}.ready.json', startup)
        for i in range(args.count):
            rootfs = run/f'rootfs_{27+i}'; rootfs.mkdir()
            pxenv = dict(env, PX4_SIMULATOR='simulink', PX4_SIM_MODEL='gz_rocket_aisheng_d75',
                         PX4_SYS_AUTOSTART=airframe.name.split('_', 1)[0], PX4_CJ_UDP_PORT=str(args.port_base+i),
                         CJ_PROBE_MAV_LOCAL=str(args.port_base+2000+10*i), CJ_PROBE_MAV_REMOTE=str(args.port_base+2001+10*i))
            registry.spawn(f'px4_{i+1}', [paths['px4_bin'], '-d', run/'etc', '-i', str(27+i), '-w', rootfs], pxenv)
        registry.spawn('gazebo', ['gz', 'sim', '-s', '-r', '--headless-rendering', '-v2', run/'world.sdf'], env)
        for i in range(args.count): registry.wait_file(run/f'observer_{i+1}.json', startup)
        for i in range(args.count): registry.wait_log(f'px4_{i+1}', 'Startup script returned successfully', startup)

        def command(module, *words, timeout_s=5):
            nonlocal commands
            record = next(p for p in registry.data['processes'] if p['name'] == 'px4_1')
            if not identity_matches(record, token): raise RuntimeError('本探针PX4身份失效，拒绝发送CLI命令')
            commands += 1
            name = f'command_{commands}_{module}'
            event = {'phase': phase, 'sim_time_s': stamp, 'module': module, 'arguments': list(words),
                     'log': str(run/'logs'/f'{name}.log')}
            report['command_history'].append(event)
            try:
                registry.run(name, [paths['px4_bin'].parent/('px4-'+module), '--instance', '27', *words], timeout_s=timeout_s, env=env)
                event['status'] = 'returned_zero'
            except BaseException as error:
                event.update(status='failed', error=str(error)); raise
            return Path(event['log'])

        def diagnostics(reason):
            snapshot = {'phase': phase, 'sim_time_s': stamp, 'wall_mono': time.monotonic(), 'reason': reason, 'topics': {}}
            for topic in ('vehicle_status', 'estimator_status_flags', 'vehicle_local_position', 'health_report', 'failsafe_flags'):
                entry = {'fields': {}}
                try:
                    log = command('listener', topic, '-n', '1', timeout_s=2)
                    entry.update(log=str(log), fields=listener_fields(log.read_text(errors='replace')))
                except Exception as error: entry['error'] = str(error)
                snapshot['topics'][topic] = entry
            snapshot['readiness'] = flight_readiness(snapshot)
            with (run/'flight_diagnostics.jsonl').open('a', encoding='utf-8') as output:
                output.write(json.dumps(snapshot, ensure_ascii=False, allow_nan=False)+'\n')
            report['latest_diagnostics'] = snapshot
            return snapshot

        phase = 'settle' if args.flight else 'bootstrap'
        phase_start = None; ground = None; hover_samples = []; hover_speeds = []; snapshot_done = False
        next_diagnostics_s = 0.
        while True:
            registry.ensure_alive()
            if (run/'stop.request').exists(): raise RuntimeError('收到本run定向停止请求')
            if time.monotonic()-wall_start > args.wall_timeout: raise TimeoutError('联调超过墙钟硬上限')
            for monitor in monitors: monitor.poll()
            observers = [json.loads((run/f'observer_{i+1}.json').read_text()) for i in range(args.count)]
            stamp = min(o['sim_time'] for o in observers)
            if any(not o.get('native_valid') or o.get('native_is_kinematic') != 1 for o in observers):
                raise RuntimeError('native基座观测无效或未进入kinematic模式')
            if not snapshot_done and stamp >= 3:
                command('listener', 'vehicle_status', '-n', '1'); snapshot_done = True
            if not args.flight:
                if args.management_check and stamp >= 2.:
                    report['management'], observers = management_check(run, registry, env, world, monitors)
                    stamp = min(x['sim_time'] for x in observers)
                    break
                if any(m.armed is True for m in monitors): raise RuntimeError('未解锁探针意外进入armed状态')
                if stamp >= args.duration: break
            else:
                z = observers[0]['root']['pose']['position'][2]
                phase_start = stamp if phase_start is None else phase_start
                if stamp >= next_diagnostics_s:
                    latest_diagnostics = diagnostics('周期状态')
                    next_diagnostics_s = stamp+2.
                if stamp-phase_start > 45:
                    raise TimeoutError('自主起降阶段超时：'+phase+'；最近就绪状态='+json.dumps((latest_diagnostics or {}).get('readiness'), ensure_ascii=False))
                if phase == 'settle' and latest_diagnostics and latest_diagnostics['readiness']['ready']:
                    ground = z; phase = 'arming_request'; phase_start = stamp
                    command('commander', 'arm'); phase = 'arm'
                elif phase == 'arm' and not monitors[0].armed and stamp-phase_start > 5:
                    raise RuntimeError('正常解锁请求后5s仍未armed；保留commander/PX4拒绝日志和health flags')
                elif phase == 'arm' and monitors[0].armed:
                    command('commander', 'takeoff'); phase = 'takeoff'; phase_start = stamp
                elif phase == 'takeoff' and z-ground >= 1.5:
                    command('commander', 'mode', 'auto:loiter'); phase = 'hover'; phase_start = stamp
                elif phase == 'hover':
                    if stamp-phase_start >= 1.:
                        hover_samples.append(z)
                        hover_speeds.append(sum(v*v for v in observers[0]['root']['linear'])**.5)
                    if z-ground < 1. or z-ground > 8.: raise RuntimeError('悬停高度越出安全包线')
                    if stamp-phase_start >= args.hover_seconds:
                        if not hover_samples or max(hover_samples)-min(hover_samples) > 1. or max(hover_speeds) > .8:
                            raise RuntimeError('悬停未满足高度跨度1m、速度0.8m/s的探针门槛')
                        command('commander', 'land'); phase = 'land'; phase_start = stamp
                elif phase == 'land' and monitors[0].landed == 1 and monitors[0].armed is False:
                    report['flight'] = {'ground_z': ground, 'hover_min_z': min(hover_samples), 'hover_max_z': max(hover_samples), 'hover_max_speed': max(hover_speeds), 'landed': True, 'disarmed': True}
                    break
            time.sleep(.02)
        if any(m.count == 0 or m.armed is None for m in monitors): raise RuntimeError('缺少专属MAVLink心跳证据')
        report.update(status='completed', sim_time_s=stamp, observers=observers, mavlink_counts=[m.count for m in monitors])
        for i in range(args.count):
            steps = [json.loads(line) for line in (run/'logs'/f'cj_{i+1}.jsonl').read_text().splitlines() if line.strip()]
            steps = [row for row in steps if row.get('event') == '物理步']
            if not steps or not any(row.get('actuator_time_usec') is not None for row in steps):
                raise RuntimeError('未收到真实PX4执行器回包')
            report.setdefault('worker_evidence', []).append({'instance': 27+i, 'steps': len(steps), 'last_end_ns': steps[-1]['end_ns'],
                  'actuator_received': True, 'motor_max': max(max(row['motors']) for row in steps)})
    except BaseException as error:
        report.update(status='failed', error=str(error), failure_phase=phase, failure_sim_time_s=stamp)
        if args.flight:
            try:
                if 'diagnostics' in locals(): diagnostics('失败现场')
            except BaseException as failure: report['failure_diagnostics_error'] = str(failure)
            log = run/'logs/px4_1.log'
            if log.exists(): report['px4_failure_tail'] = log.read_text(errors='replace').splitlines()[-100:]
            try:
                if 'command' in locals(): command('commander', 'land')
            except Exception as failure: report['emergency_land_error'] = str(failure)
        raise
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous_alarm)
        for monitor in monitors: monitor.close()
        report['cleanup'] = registry.close(report['status'], report.get('error'))
        if any(r['status'] in ('still_running', 'failed_to_reap', 'cleanup_failed') for r in report['cleanup']):
            report.update(status='failed', error=report.get('error') or '自有进程清理未完成')
        report['wall_seconds'] = time.monotonic()-wall_start
        write_json(run/'run.json', report)
        print(json.dumps({'run': str(run), 'status': report['status'], 'error': report.get('error')}, ensure_ascii=False), flush=True)
    return 0 if report['status'] == 'completed' else 1


def main(argv=None):
    args = parser().parse_args(argv)
    def interrupted(_sig, _frame): raise KeyboardInterrupt('收到停止信号')
    signal.signal(signal.SIGTERM, interrupted); signal.signal(signal.SIGINT, interrupted)
    try:
        return execute(args, *preflight(args))
    except (Exception, KeyboardInterrupt) as error:
        print('真实闭环探针失败：'+str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
