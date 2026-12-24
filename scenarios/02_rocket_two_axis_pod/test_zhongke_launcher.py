"""用隔离工具替身执行统一场景脚本，不启动仿真或终止真实进程。"""
from __future__ import annotations

import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ASSETS = HERE.parents[1].parent / 'px4-gazebo-assets'
WORLD = 'geo_32_217857_119_105878'
MODELS = ('rocket_two_axis_pod', 'rocket_aisheng_d75', 'rocket_zhongke_d80',
          'rocket_jielian_a2416a', 'rocket_aisheng_d65', 'rocket_hf_2603')
LEGACY_MODELS = MODELS[:4]
RUNTIME_ENTRIES = HERE.parents[1] / 'Tools/simulation/simulink_cj/runtime'
PASSTHROUGH_TOOLS = ('dirname', 'realpath', 'find', 'rm', 'mkdir', 'cat', 'sort')
LEGACY_BASELINE = '883925eba2'

# 所有外部进程、端口检测及 kill 均被截获；shell 分支、参数和清理流程保持真实。
TOOL = r'''import json, os, pathlib, shutil, sys, time, types
name = pathlib.Path(sys.argv[0]).name
args = sys.argv[1:]
root = pathlib.Path(os.environ['FIXTURE_ROOT'])
log = root / 'calls.jsonl'
proc_root = pathlib.Path(os.environ.get('SCENARIO02_PROC_ROOT', str(root / 'proc')))
def record(tool, argv):
    row = {'tool':tool, 'argv':argv,
           'partition':os.environ.get('GZ_PARTITION'),
           'server_config':os.environ.get('GZ_SIM_SERVER_CONFIG_PATH'),
           'system_plugin_path':os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH')}
    with log.open('a') as stream:
        stream.write(json.dumps(row, ensure_ascii=False)+'\n')
passthrough = json.loads(os.environ.get('FIXTURE_REAL_TOOLS', '{}'))
if name in passthrough:
    if os.environ.get('FIXTURE_RECORD_EXTERNAL'):
        record(name, args)
    if name == 'rm':
        for argument in args:
            if argument.startswith('-'): continue
            target=pathlib.Path(argument).resolve()
            if not target.is_relative_to(root):
                print('测试拒绝删除隔离目录外路径', file=sys.stderr)
                sys.exit(99)
    os.execv(passthrough[name], [passthrough[name], *args])
record(name, args)
def value(flag):
    return args[args.index(flag)+1]
if name == 'git':
    if 'branch' in args: print(os.environ.get('FIXTURE_ASSETS_BRANCH', 'main'))
    if 'fetch' in args and os.environ.get('FIXTURE_FETCH_FAIL'):
        print('测试远程资产仓访问失败', file=sys.stderr)
        sys.exit(1)
    if 'merge-base' in args and os.environ.get('FIXTURE_ASSETS_BEHIND'):
        sys.exit(1)
    if 'status' in args and os.environ.get('FIXTURE_ASSETS_DIRTY'):
        print(' M models/local.sdf')
    if 'rev-parse' in args: print('fixture12345')
elif name == 'pgrep':
    if os.environ.get('FIXTURE_EXISTING') or (root/'started').exists():
        (root/'stopping').touch()
        print('990001')
        sys.exit(0)
    sys.exit(1)
elif name == 'kill':
    alive = root/'alive'
    target_pid = args[-1].lstrip('-') if args else ''
    per_pid_alive = root / f'alive_{target_pid}' if target_pid.isdigit() else None
    if args[0] == '-0':
        # 启动等待阶段（非 stopping）允许后台 setsid 尚未写完 alive_<pid>；停止阶段按各 PID 独立存活标记判断。
        failed = root/'failed_pid'
        if failed.exists() and target_pid == failed.read_text().strip(): sys.exit(1)
        stopping = os.environ.get('FIXTURE_STOP') or (root/'stopping').exists()
        if not stopping:
            sys.exit(0)
        if per_pid_alive is not None and per_pid_alive.exists(): sys.exit(0)
        if any(root.glob('alive_*')): sys.exit(1)
        sys.exit(0 if alive.exists() else 1)
    if args[0] in ('-TERM','-KILL'):
        (root/'stopping').touch()
        if args[0] == '-KILL' or not os.environ.get('FIXTURE_STUBBORN'):
            if per_pid_alive is not None:
                per_pid_alive.unlink(missing_ok=True)
            if target_pid.isdigit():
                shutil.rmtree(proc_root / target_pid, ignore_errors=True)
            if not any(root.glob('alive_*')):
                alive.unlink(missing_ok=True)
elif name in ('pkill','killall','pidof','ps'):
    # 即使待测脚本误进入额外进程管理路径，也只能操作替身。
    sys.exit(0)
elif name == 'sleep':
    time.sleep(0.01)
elif name == 'setsid':
    (root/'started').touch()
    pid_str = str(os.getpid())
    fail = os.environ.get('FIXTURE_FAIL_GATEWAY')
    if fail and any('zhongke-d80/controller/service/gimbal_bridge.py' in part for part in args):
        (root/'failed_pid').write_text(pid_str)
        print('中科网关启动\n中科RTSP已启动\n测试网关启动失败', flush=True)
    else:
        cmd_tokens = list(args)
        proc_env = {}
        for key in ('GZ_PARTITION', 'GIMBAL_RUNDIR'):
            if os.environ.get(key):
                proc_env[key] = os.environ[key]
        if cmd_tokens and cmd_tokens[0] == 'env':
            idx = 1
            while idx < len(cmd_tokens):
                tok = cmd_tokens[idx]
                if tok == '-u':
                    idx += 2
                    continue
                if '=' in tok and not tok.startswith('-'):
                    k, v = tok.split('=', 1)
                    if k in ('GZ_PARTITION', 'GIMBAL_RUNDIR'):
                        proc_env[k] = v
                    idx += 1
                    continue
                break
            cmd_tokens = cmd_tokens[idx:]
        pdir = proc_root / pid_str
        pdir.mkdir(parents=True, exist_ok=True)
        (pdir / 'cmdline').write_bytes(b'\0'.join(t.encode() for t in cmd_tokens) + b'\0')
        env_bytes = b'\0'.join(f'{k}={v}'.encode() for k, v in proc_env.items())
        (pdir / 'environ').write_bytes(env_bytes + (b'\0' if env_bytes else b''))
        (pdir / 'stat').write_text(f'{pid_str} (fake) S 1 {pid_str} {pid_str} 0 -1 0 0 0 0 0 0 0 0 20 0 1 0 100\n')
        (root / f'alive_{pid_str}').touch()
        print('Startup script returned successfully\n遥测/指令服务\n网关启动\nhf-2603 二进制 TCP 网关监听\nRTSP 视频：\n中科网关启动\n中科RTSP已启动\nRTSP 服务已启动\nA2416A网关：\nA2416A H.264视频：\nA2416A RTSP服务：\n靶机管理服务已就绪\n雷达管理服务已就绪\n碰撞致损服务已就绪', flush=True)
elif name.startswith('px4-'):
    runtime = pathlib.Path(os.environ['TMPDIR'])/'px4-scenarios/02_rocket_two_axis_pod'
    if 'start' in args:
        instance = int(value('--instance'))
        with (runtime/f'logs/px4_{instance+1}.log').open('a') as stream:
            stream.write('listening for Aisheng JSON on UDP 0.0.0.0:'+value('-p')+'\n')
            stream.write('艾晟原始遥测接收已就绪 UDP 0.0.0.0:'+value('-p')+'\n')
            stream.write('中科原始遥测接收已就绪 UDP 0.0.0.0:'+value('-p')+'\n')
            stream.write('HF-2603 原始遥测接收已就绪 UDP 0.0.0.0:'+value('-p')+'\n')
elif name == 'make':
    bridge = root/'PX4-Autopilot/build/px4_sitl_default/bin/px4-zhongke_udp_bridge'
    bridge.write_bytes(pathlib.Path(sys.argv[0]).read_bytes())
    bridge.chmod(0o755)
elif name in ('python3','component-python'):
    allowed_entries = {root/'PX4-Autopilot/Tools/simulation/simulink_cj/runtime'/filename
                       for filename in ('launcher.py','stop.py')}
    if len(args) >= 2 and args[0] == '-B' and pathlib.Path(args[1]).resolve() in allowed_entries:
        # 仅这两个实际安全入口交给真解释器；不能吞掉CJ分支造成虚假通过。
        interpreter=os.environ['FIXTURE_REAL_PYTHON']
        os.execv(interpreter, [interpreter, *args])
    elif args and args[0] == '-':
        source = sys.stdin.read()
        if 'import socket' not in source: sys.exit(0)
        class Probe:
            def __init__(self, *values):
                self.values=values
                self.reuse_address=False
            def __enter__(self): return self
            def __exit__(self, *values): self.close()
            def setsockopt(self, level, option, value):
                record('port_option', [self.values[1], level, option, value])
                if (level, option) == (socket.SOL_SOCKET, socket.SO_REUSEADDR):
                    self.reuse_address=bool(value)
            def bind(self, endpoint):
                record('port_bind', list(endpoint))
                time_wait_ports = os.environ.get('FIXTURE_TIME_WAIT_PORTS', '').split(',')
                if self.values[1] == socket.SOCK_STREAM and str(endpoint[1]) in time_wait_ports:
                    record('port_time_wait', [endpoint[1]])
                    if not self.reuse_address:
                        raise OSError('测试 TCP 端口处于 TIME_WAIT')
                if str(endpoint[1]) == os.environ.get('FIXTURE_OCCUPIED_PORT'):
                    raise OSError('测试端口已被使用')
            def close(self): record('port_close', [])
        socket = types.ModuleType('socket')
        socket.AF_INET=2; socket.SOCK_DGRAM=2; socket.SOCK_STREAM=1
        socket.SOL_SOCKET=1; socket.SO_REUSEADDR=2; socket.socket=Probe
        sys.modules['socket'] = socket
        sys.argv = args
        exec(compile(source, '<端口检测>', 'exec'), {'__name__':'__main__'})
    elif any(part.endswith('generate_dynamic_model.py') for part in args):
        output = pathlib.Path(value('--output-dir'))
        output.mkdir(parents=True)
        (output/'model.sdf').write_text('<sdf version="1.9"><model name="fixture"/></sdf>')
        (output/'px4').mkdir()
        (output/'px4'/('4001_gz_'+output.name)).write_text('param set-default EKF2_HGT_REF 0\n')
    elif any(part.endswith('prepare_world.py') for part in args):
        pathlib.Path(value('--output')).write_text('<sdf version="1.9"><world name="fixture"/></sdf>')
'''


class UnifiedLauncherTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='scenario02-shell-')
        self.root = Path(self.temp.name)
        self.px4 = self.root/'PX4-Autopilot'
        self.scene = self.px4/'scenarios/02_rocket_two_axis_pod'
        self.scene.mkdir(parents=True)
        self.bin = self.root/'bin'
        self.bin.mkdir()
        self.assets = self.root/'assets'
        (self.assets/'.git').mkdir(parents=True)
        for name in ('start.sh','stop.sh'):
            shutil.copy2(HERE/name, self.scene/name)
        self.cj_runtime = self.px4/'Tools/simulation/simulink_cj/runtime'
        self.cj_runtime.mkdir(parents=True)
        # 实际入口现会执行只读ABI预检；复制其stdlib依赖，仍不提供CJ库或私有后端。
        # CJ模式必须因真实预检拒绝，不能用缺模块ImportError冒充安全失败。
        for name in ('launcher.py','stop.py','lifecycle.py','model.py','config.ini'):
            shutil.copy2(RUNTIME_ENTRIES/name, self.cj_runtime/name)
        shutil.copy2(RUNTIME_ENTRIES.parent/'check_workspace.py', self.cj_runtime.parent/'check_workspace.py')
        self.runtime = self.root/'tmp/px4-scenarios/02_rocket_two_axis_pod'
        self.runtime.parent.mkdir(parents=True)
        self.proc = self.root/'proc'
        self.proc.mkdir()
        self.locks = self.root/'locks'
        self.locks.mkdir()
        for name in ('python3','component-python','git','pgrep','kill','pkill','killall',
                     'pidof','ps','sleep','setsid','gz','cmake','make',*PASSTHROUGH_TOOLS):
            self.executable(self.bin/name, '#!'+sys.executable+'\n'+TOOL)
        self.touch(self.scene/'prepare_world.py')
        for name in ('collision_manager.py','target_manager.py','radar_manager.py'):
            self.touch(self.scene/name)
        self.touch(self.assets/f'worlds/{WORLD}/world.sdf')
        self.touch(self.assets/f'worlds/{WORLD}/metadata.json')
        for model in MODELS:
            self.touch(self.assets/f'assembledmodels/{model}/tools/generate_dynamic_model.py')
        for model in ('xiaomotuo','xiaobianfu'):
            self.touch(self.assets/f'models/vehicles/{model}/model.sdf')
        for component in ('two_axis_pod','aisheng-d75','aisheng-d65','zhongke-d80','hf-2603'):
            base = self.assets/f'models/gimbals/{component}'
            for file in ('controller/CMakeLists.txt','controller/service/gimbal_bridge.py',
                         'controller/service/rtsp_relay.py',
                         'gateway/main.py','gateway/rtsp_server.py',
                         'ground_station/main.py','ground_station/ground_station.py',
                         'common/protocol.py','common/hardware.py','parameters.ini','scripts/server.config'):
                self.touch(base/file)
        base = self.assets/'models/gimbals/jielian-A2416A'
        for file in ('CMakeLists.txt','gateway/main.py','video/rtsp_server.py',
                     'video/hardware.py','ground_station/run.sh',
                     'ground_station/config.ini'):
            self.touch(base/file)
        for name in ('px4','px4-dyt_udp_bridge','px4-aisheng_udp_bridge','px4-zhongke_udp_bridge','px4-hf2603_udp_bridge'):
            self.executable(self.px4/f'build/px4_sitl_default/bin/{name}',
                            '#!'+sys.executable+'\n'+TOOL)
        (self.px4/'build/px4_sitl_default/etc/init.d-posix/airframes').mkdir(parents=True)
        bash_env = self.root/'bash_env'
        bash_env.write_text('kill() { "$FIXTURE_BIN/kill" "$@"; }\n')
        self.env = dict(os.environ, FIXTURE_ROOT=str(self.root), FIXTURE_BIN=str(self.bin),
                        BASH_ENV=str(bash_env), TMPDIR=str(self.root/'tmp'),
                        SCENARIO02_PROC_ROOT=str(self.proc),
                        SCENARIO02_PX4_LOCK_DIR=str(self.locks),
                        PX4_GAZEBO_ASSETS_ROOT=str(self.assets),
                        GIMBAL_PYTHON=str(self.bin/'component-python'),
                        FIXTURE_REAL_PYTHON=sys.executable,
                        FIXTURE_REAL_TOOLS=json.dumps({name: shutil.which(name)
                                                       for name in PASSTHROUGH_TOOLS}),
                        PATH=str(self.bin)+os.pathsep+os.environ['PATH'])

    def tearDown(self):
        self.temp.cleanup()

    @staticmethod
    def touch(path):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()

    @staticmethod
    def executable(path, source):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(source)
        path.chmod(0o755)

    def calls(self, tool=None):
        path = self.root/'calls.jsonl'
        rows = [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []
        return [row for row in rows if tool is None or row['tool'] == tool]

    def run_script(self, name='start.sh', argv=(), env=None):
        return subprocess.run(['bash', str(self.scene/name), *argv], env=env or self.env,
                              text=True, capture_output=True, timeout=30)

    def start(self, model=MODELS[2], extra=()):
        result = self.run_script(argv=['--aircraft-model',model,'--advertise-host','192.0.2.56',*extra])
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
        return result

    def commands(self, ending):
        return [row['argv'] for row in self.calls() if any(isinstance(part,str) and part.endswith(ending) for part in row['argv'])]

    @staticmethod
    def option(argv, flag):
        return argv[argv.index(flag)+1]

    def add_fake_proc(self, pid, argv, env=None, state='S'):
        pdir = self.proc / str(pid)
        pdir.mkdir(parents=True, exist_ok=True)
        (pdir / 'cmdline').write_bytes(b'\0'.join(item.encode() for item in argv) + b'\0')
        env_bytes = b'\0'.join(f'{k}={v}'.encode() for k, v in (env or {}).items())
        (pdir / 'environ').write_bytes(env_bytes + (b'\0' if env_bytes else b''))
        (pdir / 'stat').write_text(f'{pid} (fake) {state} 1 {pid} {pid} 0 -1 0 0 0 0 0 0 0 0 20 0 1 0 100\n')
        if state != 'Z':
            (self.root / f'alive_{pid}').touch()

    def seed_foreign_slot_b(self):
        slot_b_env = {'GZ_PARTITION': 'px4_slot_b_8b4d',
                      'GIMBAL_RUNDIR': '/tmp/px4-sim-manager/run_20261109T153000Z_b_8b4d/gimbal_1'}
        slot_b_pids = (880010, 880011, 880012, 880013, 880014, 880015)
        self.add_fake_proc(880010, ['/home/aeroarx/lyh/px4-sim-41/PX4-Autopilot/build/px4_sitl_default/bin/px4',
                                    '-d', '/tmp/px4-sim-manager/run_20261109T153000Z_b_8b4d/etc', '-i', '10',
                                    '-w', '/tmp/px4-sim-manager/run_20261109T153000Z_b_8b4d/rootfs_1'], slot_b_env)
        self.add_fake_proc(880011, ['gz', 'sim', '-r', '-s', '--headless-rendering',
                                    '/tmp/px4-sim-manager/run_20261109T153000Z_b_8b4d/world.sdf'], slot_b_env)
        self.add_fake_proc(880012, ['python3', '/home/aeroarx/lyh/px4-sim-41/px4-gazebo-assets/models/gimbals/two_axis_pod/controller/service/gimbal_bridge.py'], slot_b_env)
        self.add_fake_proc(880013, ['python3', '/home/aeroarx/lyh/px4-sim-41/px4-gazebo-assets/models/gimbals/two_axis_pod/controller/service/rtsp_relay.py', '--port', '9555'], slot_b_env)
        self.add_fake_proc(880014, ['python3', '/home/aeroarx/lyh/px4-sim-41/PX4-Autopilot/scenarios/02_rocket_two_axis_pod/target_manager.py', '--world', WORLD], slot_b_env)
        self.add_fake_proc(880015, ['python3', '/home/aeroarx/lyh/px4-sim-41/PX4-Autopilot/scenarios/02_rocket_two_axis_pod/collision_manager.py', '--aircraft-count', '1'], slot_b_env)
        return set(slot_b_pids)

    def reset_invocation(self):
        for name in ('started', 'stopping', 'alive', 'failed_pid', 'calls.jsonl'):
            (self.root/name).unlink(missing_ok=True)
        for marker in self.root.glob('alive_*'):
            marker.unlink(missing_ok=True)
        shutil.rmtree(self.proc, ignore_errors=True)
        self.proc.mkdir(exist_ok=True)
        shutil.rmtree(self.locks, ignore_errors=True)
        self.locks.mkdir(exist_ok=True)
        shutil.rmtree(self.runtime, ignore_errors=True)

    def public_snapshot(self, result):
        # 异步替身的实际PID、就绪轮询次数不属于公开启动协议。
        calls = [row for row in self.calls() if row['tool'] not in ('kill', 'sleep')]
        files = {}
        if self.runtime.exists():
            for path in sorted(self.runtime.rglob('*')):
                relative = path.relative_to(self.runtime)
                if relative.parts[0] in ('pids', 'logs'):
                    continue
                if path.is_symlink():
                    files[str(relative)] = ('symlink', os.readlink(path))
                elif path.is_file():
                    files[str(relative)] = ('bytes', path.read_bytes())
        return {'calls': sorted(json.dumps(row, sort_keys=True) for row in calls),
                'files': files, 'stdout': result.stdout, 'stderr': result.stderr}

    def baseline_script(self, name):
        # 仅只读Git取出行为基准；旧脚本也只能在同一隔离工具夹具中执行。
        result = subprocess.run(
            ['git', '-C', str(HERE.parents[1]), 'show',
             f'{LEGACY_BASELINE}:scenarios/02_rocket_two_axis_pod/{name}'],
            text=True, capture_output=True, timeout=10)
        if result.returncode:
            self.skipTest('当前checkout缺少旧路径行为基准，不能作基线对照')
        return result.stdout

    def seed_protected_runtime(self):
        self.runtime.mkdir(parents=True, exist_ok=True)
        (self.runtime/'pids').mkdir(exist_ok=True)
        (self.runtime/'pids/protected.pid').write_text('990001\n')
        (self.runtime/'保留.txt').write_text('已有运行目录必须保持')

    def test_default_uses_all_four_models_without_cj_dependencies(self):
        # 无开关时，即使CJ入口不存在也须使用完整原链路。
        shutil.rmtree(self.cj_runtime)
        for model in MODELS:
            with self.subTest(model=model):
                self.reset_invocation()
                self.start(model, extra=('--offline', '--gui', '-n', '2',
                    '--enable-collision', '--wind-speed', '12.5', '--wind-direction', '90'))
                self.assertFalse(any('--simulink' in part for row in self.calls()
                                     for part in row['argv'] if isinstance(part, str)))
                self.assertFalse((self.px4/'Tools/simulation/simulink_cj/g2').exists())
                self.assertFalse((self.px4/'Tools/simulation/simulink_cj/kinematic').exists())

    def test_default_start_uses_unified_8554_rtsp_for_all_models(self):
        prefixes = {
            'rocket_two_axis_pod': 'two_axis_pod',
            'rocket_aisheng_d75': 'aisheng_d75',
            'rocket_aisheng_d65': 'aisheng_d65',
            'rocket_zhongke_d80': 'zhongke_d80',
            'rocket_jielian_a2416a': 'jielian_a2416a',
            'rocket_hf_2603': 'hf_2603',
        }
        for model in MODELS:
            with self.subTest(model=model):
                self.reset_invocation()
                result = self.start(model, extra=('--offline', '--gui', '-n', '2'))
                rows = self.runtime.joinpath('interfaces.tsv').read_text().splitlines()
                self.assertEqual(len(rows), 3)
                prefix = prefixes[model]
                for number in (1, 2):
                    expected_url = f'rtsp://192.0.2.56:8554/{prefix}_{number}'
                    self.assertIn(expected_url, rows[number])
                    self.assertIn(expected_url, result.stdout)
                checked_ports = {row['argv'][1] for row in self.calls('port_bind')}
                self.assertIn(8554, checked_ports)
                self.assertNotIn(8555, checked_ports)
                self.assertNotIn(8566, checked_ports)

    def test_start_flag_executes_actual_safe_entry_and_preserves_original_argv(self):
        self.seed_protected_runtime()
        shutil.rmtree(self.assets)
        for model in MODELS:
            for mode in (('--simulink',),):
                with self.subTest(model=model, mode=mode):
                    (self.root/'calls.jsonl').unlink(missing_ok=True)
                    argv = ['--aircraft-model', model, '--offline', '--gui', '-n', '2',
                            *mode, '--wind-speed', '12.5', '--wind-direction', '90']
                    result = self.run_script(argv=argv,
                        env=dict(self.env, FIXTURE_RECORD_EXTERNAL='1', FIXTURE_EXISTING='1'))
                    self.assertEqual(result.returncode, 1, result.stdout+result.stderr)
                    self.assertEqual(result.stdout, '')
                    self.assertIn('正式链路尚未就绪', result.stderr)
                    self.assertEqual([row['argv'] for row in self.calls('python3')],
                        [['-B', str(self.cj_runtime/'launcher.py'), *argv]])
                    self.assertTrue(all(row['tool'] in ('dirname', 'python3') for row in self.calls()))
                    self.assertEqual((self.runtime/'保留.txt').read_text(), '已有运行目录必须保持')
                    self.assertTrue((self.runtime/'pids/protected.pid').exists())
                    self.assertFalse((self.root/'started').exists())

    def test_valued_or_repeated_simulink_flag_is_rejected_without_run_side_effects(self):
        invalid = [('--simu',), ('--simulink', ''), ('--simulink=',),
                   ('--simulink', '--simulink')]
        for value in ('true', 'false', 'True', 'FALSE', 'TRUE', 'False', 'yes', 'no', '1', '0',
                      ' true', 'false ', 'true=false'):
            invalid.extend([('--simulink', value), ('--simulink=' + value,)])
        invalid.extend([('--simulink', '--simulink=true'),
                        ('--simulink=false', '--simulink'),
                        ('--simulink=true', '--simulink=false')])
        self.seed_protected_runtime()
        for script in ('start.sh', 'stop.sh'):
            for argv in invalid:
                with self.subTest(script=script, argv=argv):
                    (self.root/'calls.jsonl').unlink(missing_ok=True)
                    result = self.run_script(script, argv,
                        env=dict(self.env, FIXTURE_RECORD_EXTERNAL='1', FIXTURE_EXISTING='1'))
                    self.assertEqual(result.returncode, 2, result.stdout+result.stderr)
                    # 未知参数允许读取帮助文本；不得进入路径解析、构建、探测或清理。
                    self.assertTrue(all(row['tool'] == 'cat' and not row['argv']
                                        for row in self.calls()))
                    self.assertTrue((self.runtime/'保留.txt').exists())

    def test_flag_still_validates_all_existing_start_parameters_before_dispatch(self):
        invalid = [('-n', '0'), ('--encoder', 'cpu'), ('--wind-speed', 'nan'),
                   ('--wind-direction', '360'), ('--flight-vibration', 'bad'),
                   ('--aircraft-model', 'bad'), ('--target-sysid', '0'),
                   ('--aircraft-model', MODELS[2], '--tracking-backend', 'csrt')]
        for argv in invalid:
            with self.subTest(argv=argv):
                result = self.run_script(argv=('--simulink', *argv),
                    env=dict(self.env, FIXTURE_RECORD_EXTERNAL='1'))
                self.assertEqual(result.returncode, 2, result.stdout+result.stderr)
                self.assertFalse(self.calls())
                self.assertFalse(self.runtime.exists())

    def test_stop_flag_executes_actual_safe_entry_without_search_or_cleanup(self):
        self.seed_protected_runtime()
        (self.root/'alive').touch()
        for argv in (('--simulink',),):
            with self.subTest(argv=argv):
                (self.root/'calls.jsonl').unlink(missing_ok=True)
                result = self.run_script('stop.sh', argv,
                    env=dict(self.env, FIXTURE_RECORD_EXTERNAL='1', FIXTURE_EXISTING='1'))
                self.assertEqual(result.returncode, 1, result.stdout+result.stderr)
                self.assertEqual(result.stdout, '')
                self.assertIn('尚未就绪', result.stderr)
                self.assertIn('未停止任何进程', result.stderr)
                self.assertEqual([row['argv'] for row in self.calls('python3')],
                    [['-B', str(self.cj_runtime/'stop.py'), *argv]])
                self.assertTrue(all(row['tool'] in ('dirname', 'python3') for row in self.calls()))
                self.assertTrue((self.root/'alive').exists())
                self.assertTrue((self.runtime/'pids/protected.pid').exists())
                self.assertTrue((self.runtime/'保留.txt').exists())

    def test_scoped_stop_only_targets_own_partition_and_never_kills_foreign_slots(self):
        shutil.rmtree(self.cj_runtime)
        own_env = {'GZ_PARTITION': 'px4_scenario_02_rocket_two_axis_pod'}
        slot_b_pids = self.seed_foreign_slot_b()
        self.seed_protected_runtime()
        # 既有 pid 文件中混入一个 PID 复用后的无关进程，不应被误杀。
        (self.runtime/'pids/reused.pid').write_text('990099\n')
        self.add_fake_proc(990099, ['python3', '/usr/bin/unrelated_service.py'], {'GZ_PARTITION': 'unrelated'})
        # 本场景主进程与脱离父进程组的子服务（video_worker / rtsp_relay）。
        self.add_fake_proc(990001, [str(self.px4/'build/px4_sitl_default/bin/px4'), '-d', str(self.runtime/'etc'), '-i', '0'], own_env)
        self.add_fake_proc(990002, ['gz', 'sim', '-r', '-s', str(self.runtime/'world.sdf')], own_env)
        self.add_fake_proc(990003, ['python3', '-m', 'gateway.video_worker'], own_env)
        self.add_fake_proc(990004, ['python3', str(self.assets/'models/gimbals/two_axis_pod/controller/service/rtsp_relay.py'), '--port', '8554'], own_env)

        result = self.run_script('stop.sh', env=dict(self.env, FIXTURE_STOP='1', FIXTURE_STUBBORN='1'))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertFalse(self.calls('pgrep'))
        self.assertFalse(self.runtime.exists())

        signaled_term = {int(row['argv'][-1].lstrip('-')) for row in self.calls('kill') if row['argv'][0] == '-TERM'}
        signaled_kill = {int(row['argv'][-1].lstrip('-')) for row in self.calls('kill') if row['argv'][0] == '-KILL'}
        self.assertEqual(signaled_term, {990001, 990002, 990003, 990004})
        self.assertEqual(signaled_kill, {990001, 990002, 990003, 990004})
        self.assertTrue(signaled_term.isdisjoint(slot_b_pids | {990099}))
        self.assertTrue(signaled_kill.isdisjoint(slot_b_pids | {990099}))
        for foreign_pid in slot_b_pids | {990099}:
            self.assertTrue((self.proc / str(foreign_pid)).exists())
            self.assertTrue((self.root / f'alive_{foreign_pid}').exists())

    def test_online_fetch_failure_stops_before_build_or_launch(self):
        result = self.run_script(env=dict(self.env, FIXTURE_FETCH_FAIL='1'))
        self.assertEqual(result.returncode, 1, result.stdout+result.stderr)
        self.assertIn('无法获取资产仓 origin/main', result.stderr)
        git_calls = [row['argv'] for row in self.calls('git')]
        self.assertEqual(sum('fetch' in argv for argv in git_calls), 1)
        self.assertFalse(any('merge-base' in argv for argv in git_calls))
        self.assertFalse(self.calls('cmake'))
        self.assertFalse(self.calls('setsid'))
        self.assertFalse(self.runtime.exists())

    def test_online_outdated_assets_stop_before_build_or_launch(self):
        result = self.run_script(env=dict(self.env, FIXTURE_ASSETS_BEHIND='1'))
        self.assertEqual(result.returncode, 1, result.stdout+result.stderr)
        self.assertIn('本地 main 未包含最新 origin/main', result.stderr)
        git_calls = [row['argv'] for row in self.calls('git')]
        self.assertTrue(any('fetch' in argv for argv in git_calls))
        self.assertTrue(any('merge-base' in argv for argv in git_calls))
        self.assertFalse(self.calls('cmake'))
        self.assertFalse(self.calls('setsid'))
        self.assertFalse(self.runtime.exists())

    def test_offline_uses_local_worktree_without_remote_or_ancestry_check(self):
        # 即使远程不可达、本地未包含远程提交且工作区有修改，也可显式离线启动。
        self.env.update(FIXTURE_FETCH_FAIL='1', FIXTURE_ASSETS_BEHIND='1',
                        FIXTURE_ASSETS_DIRTY='1')
        result = self.start(extra=('--offline',))
        git_calls = [row['argv'] for row in self.calls('git')]
        self.assertFalse(any('fetch' in argv or 'merge-base' in argv or 'clone' in argv
                             for argv in git_calls))
        self.assertTrue(any('rev-parse' in argv for argv in git_calls))
        self.assertTrue(self.calls('setsid'))
        self.assertTrue(self.runtime.joinpath('interfaces.tsv').exists())
        self.assertIn('离线', result.stdout)
        self.assertIn('fixture12345', result.stdout)

    def test_offline_missing_assets_does_not_clone_or_create_directories(self):
        missing_assets = self.root/'missing-parent/assets'
        result = self.run_script(argv=('--offline',),
                                 env=dict(self.env, PX4_GAZEBO_ASSETS_ROOT=str(missing_assets)))
        self.assertEqual(result.returncode, 1, result.stdout+result.stderr)
        self.assertIn('离线', result.stderr)
        self.assertIn(str(missing_assets), result.stderr)
        self.assertFalse(missing_assets.parent.exists())
        self.assertFalse(self.calls('git'))
        self.assertFalse(self.calls('cmake'))
        self.assertFalse(self.calls('setsid'))

    def test_allows_assets_outside_main_without_origin_main_check(self):
        for extra in ((), ('--offline',)):
            with self.subTest(extra=extra):
                self.reset_invocation()
                result = self.run_script(
                    argv=['--aircraft-model', MODELS[2], '--advertise-host', '192.0.2.56', *extra],
                    env=dict(self.env, FIXTURE_ASSETS_BRANCH='feature/local',
                             FIXTURE_FETCH_FAIL='1', FIXTURE_ASSETS_BEHIND='1'),
                )
                self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                git_calls = [row['argv'] for row in self.calls('git')]
                self.assertTrue(any('branch' in argv for argv in git_calls))
                self.assertFalse(any('fetch' in argv or 'merge-base' in argv for argv in git_calls))
                self.assertTrue(self.calls('setsid'))

    def test_help_lists_offline_and_wind_coordinates_without_probing_tools(self):
        result = self.run_script(argv=('--help',))
        self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
        self.assertIn('--offline', result.stdout)
        self.assertIn('--simulink', result.stdout)
        self.assertNotIn('--simulink BOOL', result.stdout)
        self.assertNotIn('--simulink true|false', result.stdout)
        self.assertNotIn('当前正式链路尚未就绪，不启动场景', result.stdout)
        self.assertIn('--wind-speed', result.stdout)
        self.assertIn('--wind-direction', result.stdout)
        self.assertIn('0°向东(+X)、90°向北(+Y)', result.stdout)
        self.assertFalse(self.calls())

    def test_wind_defaults_to_off_without_prepare_arguments(self):
        result = self.start()
        prepare = self.commands('prepare_world.py')[0]
        self.assertNotIn('--wind-speed', prepare)
        self.assertNotIn('--wind-direction', prepare)
        self.assertIn('风场：          已关闭（0 m/s）', result.stdout)

    def test_wind_arguments_are_forwarded_for_every_aircraft_model(self):
        for model in MODELS:
            with self.subTest(model=model):
                self.reset_invocation()
                result = self.start(
                    model,
                    extra=('--wind-speed', '12.5', '--wind-direction', '90.25'),
                )
                prepare = self.commands('prepare_world.py')[0]
                self.assertEqual(self.option(prepare, '--wind-speed'), '12.5')
                self.assertEqual(self.option(prepare, '--wind-direction'), '90.25')
                self.assertIn(
                    '风场：          12.5 m/s，ENU 去向角 90.25°',
                    result.stdout,
                )

    def test_bad_or_missing_wind_values_fail_before_any_external_tool(self):
        cases = (
            ('--wind-speed',),
            ('--wind-direction',),
            ('--wind-speed', '-1'),
            ('--wind-speed', '100.0001'),
            ('--wind-speed', 'nan'),
            ('--wind-speed', 'inf'),
            ('--wind-direction', '-0.1'),
            ('--wind-direction', '360'),
            ('--wind-direction', '360.0'),
            ('--wind-direction', 'nan'),
        )
        for argv in cases:
            with self.subTest(argv=argv):
                result = self.run_script(argv=argv)
                self.assertEqual(result.returncode, 2, result.stdout+result.stderr)
                self.assertFalse(self.calls())

    def test_vibration_defaults_to_off_without_optional_asset_dependency(self):
        self.start(extra=('--flight-vibration','off'))
        self.assertFalse(any('rocket_racing_quad/controller' in ' '.join(row['argv'])
                             for row in self.calls('cmake')))
        prepare = self.commands('prepare_world.py')[0]
        self.assertNotIn('--flight-vibration', prepare)
        self.assertFalse(self.commands('configure_vibration.py'))
        self.assertTrue(all('rocket_racing_quad/controller' not in (row['system_plugin_path'] or '')
                            for row in self.calls('setsid')))

    def test_headless_starts_target_command_service_without_gui_or_radar(self):
        result = self.start(extra=('--target-qgc-address', '127.0.0.2:14551',
                                   '--target-sysid', '201'))
        managers = self.commands('target_manager.py')
        self.assertEqual(len(managers), 1)
        self.assertEqual(self.option(managers[0], '--qgc-address'), '127.0.0.2:14551')
        self.assertEqual(self.option(managers[0], '--mavlink-system-id'), '201')
        self.assertFalse(self.commands('radar_manager.py'))
        self.assertNotIn('--target-control', self.commands('prepare_world.py')[0])
        gazebo = [row['argv'] for row in self.calls('setsid') if 'sim' in row['argv']]
        self.assertEqual(len(gazebo), 1)
        self.assertIn('-s', gazebo[0])
        builds = [row['argv'] for row in self.calls('cmake')
                  if '--target' in row['argv']]
        self.assertTrue(any('CollisionMonitor' in argv and 'TargetTrajectory' in argv
                            for argv in builds))
        self.assertIn('/scenario/02/target/command', result.stdout)
        self.assertIn('udp://127.0.0.2:14551，SYSID=201', result.stdout)

    def test_vibration_enabled_builds_plugin_and_passes_profile_for_every_model(self):
        # 外部工具被隔离替身截获；验证实际shell分支与传参。
        directory = self.assets/'models/vehicles/rocket_racing_quad'
        for file in ('controller/CMakeLists.txt','tools/configure_vibration.py','config/flight_hover.json'):
            self.touch(directory/file)
        for model in MODELS:
            with self.subTest(model=model):
                self.start(model,extra=('--flight-vibration','afly5','-n','2'))
                build = [row['argv'] for row in self.calls('cmake')
                         if str(directory/'controller') in row['argv']]
                self.assertTrue(build)
                prepare = self.commands('prepare_world.py')[-1]
                self.assertEqual(self.option(prepare,'--flight-vibration'),'afly5')
                self.assertEqual(prepare.count('--model'),2)
                configure = self.commands('configure_vibration.py')[-1]
                self.assertEqual(self.option(configure,'--profile'),str(directory/'config/flight_hover.json'))
                self.assertIn('/etc/init.d-posix/airframes/',self.option(configure,'--airframe'))
                gz = [row for row in self.calls('setsid') if 'gz' in row['argv']][-1]
                self.assertIn(str(directory/'controller/build/lib'),
                              next(part for part in gz['argv'] if part.startswith('GZ_SIM_SYSTEM_PLUGIN_PATH=')))
                self.run_script('stop.sh')
                (self.root/'started').unlink(missing_ok=True)
                (self.root/'stopping').unlink(missing_ok=True)

    def test_bad_or_missing_vibration_profile_fails_before_process_probe(self):
        for argv in [('--flight-vibration',),('--flight-vibration','unknown')]:
            with self.subTest(argv=argv):
                result = self.run_script(argv=argv)
                self.assertEqual(result.returncode,2,result.stdout+result.stderr)
                self.assertFalse(self.calls())

    def test_enabled_vibration_missing_asset_reports_before_launch(self):
        result = self.run_script(argv=('--flight-vibration','afly5'))
        self.assertEqual(result.returncode,1,result.stdout+result.stderr)
        self.assertIn('rocket_racing_quad/controller/CMakeLists.txt', result.stderr)
        self.assertFalse(self.calls('setsid'))

    def test_four_models_share_the_public_flow_and_select_their_bridge(self):
        bridges = ('dyt_udp_bridge','aisheng_udp_bridge','zhongke_udp_bridge','aisheng_udp_bridge','aisheng_udp_bridge','hf2603_udp_bridge')
        ports = (8770,8001,8880,8001,8001,8001)
        for model, bridge, port in zip(MODELS, bridges, ports):
            with self.subTest(model=model):
                self.reset_invocation()
                extra = ('--tracking-backend','csrt') if model in ('rocket_two_axis_pod','rocket_aisheng_d75','rocket_aisheng_d65','rocket_hf_2603') else ()
                self.start(model,extra)
                generators = self.commands('generate_dynamic_model.py')
                self.assertEqual(len(generators), 1)
                self.assertIn('/assembledmodels/'+model+'/', generators[0][0])
                self.assertEqual(self.option(generators[0],'--topic-prefix'), '/uav_1/pod')
                self.assertEqual(len(self.commands('prepare_world.py')), 1)
                self.assertEqual(self.option(self.commands('prepare_world.py')[0],'--tracking-backend'),
                                 'csrt' if extra else 'sim_truth')
                bridge_calls = [r for r in self.calls() if r['tool'].startswith('px4-')]
                self.assertEqual({r['tool'] for r in bridge_calls}, {'px4-'+bridge})
                self.assertFalse(self.calls('make'),'对应机型的PX4和遥测桥齐全时无需构建')
                ports = [r['argv'][1] for r in self.calls('port_bind')]
                self.assertIn(port, ports)
                table = self.runtime.joinpath('interfaces.tsv').read_text()
                if model in ('rocket_aisheng_d75', 'rocket_aisheng_d65', 'rocket_hf_2603'):
                    self.assertIn('\tcontrol_tcp\t', table.splitlines()[0])
                configs = list(self.runtime.rglob('*.ini'))
                if model == MODELS[3]:
                    self.assertEqual(len(configs), 1)
                    self.assertIn('发送艾晟报文', configs[0].read_text())
                    self.assertIn('[binary_forward]', configs[0].read_text())
                else:
                    self.assertFalse(configs)

    def test_two_zhongke_aircraft_use_identical_generator_and_gateway_overrides(self):
        result = self.start(extra=('-n','2','--gui','--enable-collision'))
        generators = self.commands('generate_dynamic_model.py')
        gateways = [argv for argv in self.commands('gimbal_bridge.py') if any('zhongke-d80/controller/service/' in p for p in argv)]
        self.assertEqual(len(generators), 2)
        self.assertEqual(len(gateways), 2)
        fields = ('--config','--model','--aircraft-id','--world','--udp-bind','--udp-port',
                  '--rtsp-bind','--rtsp-port','--rtsp-mount','--topic-prefix')
        for number, (generator,gateway) in enumerate(zip(generators,gateways), 1):
            with self.subTest(aircraft=number):
                for flag in fields:
                    self.assertEqual(self.option(generator,flag), self.option(gateway,flag), flag)
                self.assertEqual(self.option(generator,'--config'),
                                 str(self.assets/'models/gimbals/zhongke-d80/parameters.ini'))
                self.assertEqual(self.option(generator,'--model'), f'rocket_zhongke_d80_{number}')
                self.assertEqual(self.option(generator,'--aircraft-id'), str(number))
                self.assertEqual(self.option(generator,'--udp-port'), str(8879+number))
                self.assertEqual(self.option(generator,'--rtsp-port'), '8554')
                self.assertEqual(self.option(generator,'--rtsp-mount'), f'/zhongke_d80_{number}')
                targets = lambda argv: [argv[i+1] for i, item in enumerate(argv) if item == '--target-name']
                expected = [
                    'rocket_zhongke_d80_1', 'rocket_zhongke_d80_2',
                    'xiaomotuo', 'xiaomotuo_2', 'xiaomotuo_3', 'xiaomotuo_4',
                    'xiaobianfu', 'xiaobianfu_2', 'xiaobianfu_3', 'xiaobianfu_4',
                ]
                self.assertEqual(targets(generator), expected)
                self.assertEqual(targets(gateway), expected)
        for script in ('target_manager.py','radar_manager.py','collision_manager.py'):
            self.assertEqual(len(self.commands(script)), 1)
        self.assertIn('--enable-collision', self.commands('collision_manager.py')[0])
        self.assertIn('--target-control', self.commands('prepare_world.py')[0])
        gazebo = [row for row in self.calls('setsid') if 'sim' in row['argv']]
        self.assertEqual(len(gazebo), 2)
        self.assertTrue(all(row['partition'] == 'px4_scenario_02_rocket_two_axis_pod' for row in gazebo))
        self.assertTrue(all('two_axis_pod/scripts/server.config' not in (row['server_config'] or '') for row in gazebo))
        stations = [shlex.split(line.split('command: ',1)[1]) for line in result.stdout.splitlines()
                    if '地面站 command: ' in line]
        self.assertEqual(len(stations), 2)
        for number, command in enumerate(stations, 1):
            self.assertIn('--config',command)
            self.assertEqual(self.option(command,'--udp-port'), str(8879+number))
            self.assertEqual(self.option(command,'--forward-port'), str(9099+number))
            self.assertEqual(self.option(command,'--binary-forward-port'), str(8999+number))
            self.assertEqual(self.option(command,'--rtsp-url'), f'rtsp://192.0.2.56:8554/zhongke_d80_{number}')
            self.assertNotIn('--station-config',command)
        table = self.runtime.joinpath('interfaces.tsv').read_text()
        self.assertIn('14580',table)
        self.assertIn('14581',table)
        rows = table.splitlines()
        self.assertEqual(rows[0].split('\t'),
                         ['aircraft_id','model','mavsdk_udp','control_udp','zhongke_binary_udp',
                          'json_forward_udp','rtsp_url'])
        for number, row in enumerate(rows[1:], 1):
            self.assertEqual(row.split('\t')[4], str(8999+number))
            self.assertEqual(row.split('\t')[5], str(9099+number))
            self.assertIn(f'中科原始帧：   udp://192.0.2.56:{8999+number}',result.stdout)
            self.assertIn(f'中科 JSON：     udp://192.0.2.56:{9099+number}',result.stdout)
        self.assertIn('手动点击“发送二进制报文”',result.stdout)
        bridge_calls = [row['argv'] for row in self.calls('px4-zhongke_udp_bridge') if 'start' in row['argv']]
        self.assertEqual([(self.option(argv,'--instance'), self.option(argv,'-p')) for argv in bridge_calls],
                         [('0','9000'),('1','9001')])
        self.assertFalse(self.calls('px4-dyt_udp_bridge'))
        self.assertFalse(self.calls('px4-aisheng_udp_bridge'))
        self.assertFalse(list(self.runtime.rglob('*.ini')))
        checked_ports = {row['argv'][1] for row in self.calls('port_bind')}
        self.assertTrue({8880,8881,9000,9001,8554,14280,14281,18570,18571,14580,14581,13030,13031} <= checked_ports)
        self.assertEqual(len(self.calls('port_bind')),len(self.calls('port_close')))

    def test_two_jielian_aircraft_isolate_gateway_rtsp_gcs_and_reuse_aisheng_bridge(self):
        result = self.start(MODELS[3], extra=('-n', '2', '--gui'))
        gateways = self.commands('main.py')
        rtsp_servers = self.commands('rtsp_server.py')
        self.assertEqual(len(gateways), 2)
        self.assertEqual(len(rtsp_servers), 1)
        rtsp = rtsp_servers[0]
        self.assertTrue(any('/jielian-A2416A/video/rtsp_server.py' in part for part in rtsp))
        self.assertEqual(self.option(rtsp, '--rtsp-port'), '8554')
        streams = [rtsp[idx + 1] for idx, part in enumerate(rtsp) if part == '--stream']
        self.assertEqual(streams, ['/jielian_a2416a_1:7001', '/jielian_a2416a_2:7002'])
        for number, gateway in enumerate(gateways, 1):
            index = number - 1
            self.assertTrue(any('/jielian-A2416A/gateway/main.py' in part for part in gateway))
            self.assertEqual(self.option(gateway, '--port'), str(8001 + index))
            self.assertEqual(self.option(gateway, '--topic-prefix'), f'/uav_{number}/pod')
            self.assertEqual(self.option(gateway, '--rtp-port'), str(7001 + index))

        bridge_calls = [row['argv'] for row in self.calls('px4-aisheng_udp_bridge')
                        if 'start' in row['argv']]
        self.assertEqual(
            [(self.option(argv, '--instance'), self.option(argv, '-p'))
             for argv in bridge_calls],
            [('0', '9000'), ('1', '9001')],
        )
        self.assertFalse(self.calls('px4-jielian_udp_bridge'))
        configs = sorted(self.runtime.glob('ground_station/aircraft_*.ini'))
        self.assertEqual(len(configs), 2)
        for number, config in enumerate(configs, 1):
            text = config.read_text()
            self.assertIn(f'port = {8000 + number}', text)
            self.assertIn(f'port = {8999 + number}', text)
            self.assertIn(f'port = {9099 + number}', text)
            self.assertIn(f'rtsp://192.0.2.56:8554/jielian_a2416a_{number}', text)
            self.assertIn('发送艾晟报文', text)
            self.assertIn('[binary_forward]', text)
        rows = self.runtime.joinpath('interfaces.tsv').read_text().splitlines()
        self.assertEqual(
            rows[0].split('\t'),
            ['aircraft_id', 'model', 'mavsdk_udp', 'control_tcp', 'aisheng_binary_udp',
             'json_forward_udp', 'rtsp_url', 'ground_station_config'],
        )
        self.assertEqual(len(rows), 3)
        self.assertIn('手动点击“发送二进制报文”', result.stdout)
        checked_ports = {row['argv'][1] for row in self.calls('port_bind')}
        self.assertTrue({8001, 8002, 9000, 9001, 7001, 7002, 8554}
                        <= checked_ports)
        self.assertNotIn(8555, checked_ports)
        self.assertEqual(len(self.calls('port_bind')), len(self.calls('port_close')))

    def test_two_aisheng_d65_aircraft_isolate_paths_rtsp_and_ports(self):
        result = self.start(MODELS[4], extra=('-n', '2', '--gui'))
        gateways = self.commands('main.py')
        self.assertEqual(len(gateways), 2)
        for number, gateway in enumerate(gateways, 1):
            index = number - 1
            self.assertTrue(any('/aisheng-d65/gateway/main.py' in part for part in gateway))
            self.assertFalse(any('aisheng-d75' in part for part in gateway))
            self.assertEqual(self.option(gateway, '--control-port'), str(8001 + index))
            self.assertEqual(self.option(gateway, '--topic-prefix'), f'/uav_{number}/pod')
            self.assertEqual(self.option(gateway, '--video-port'), str(7001 + index))
            self.assertIn('--external-rtsp', gateway)
            self.assertEqual(self.option(gateway, '--rtsp-port'), '8554')
            self.assertEqual(self.option(gateway, '--rtsp-mount'), f'/aisheng_d65_{number}')
        rtsp_servers = self.commands('rtsp_server.py')
        self.assertEqual(len(rtsp_servers), 1)
        self.assertTrue(any('/aisheng-d65/gateway/rtsp_server.py' in part for part in rtsp_servers[0]))
        self.assertEqual(self.option(rtsp_servers[0], '--rtsp-port'), '8554')
        d65_streams = [rtsp_servers[0][idx + 1] for idx, part in enumerate(rtsp_servers[0]) if part == '--stream']
        self.assertEqual(d65_streams, ['/aisheng_d65_1:7001', '/aisheng_d65_2:7002'])
        cmake_calls = [' '.join(row['argv']) for row in self.calls('cmake')]
        self.assertTrue(any('models/gimbals/aisheng-d65/controller' in item for item in cmake_calls))
        self.assertFalse(any('aisheng-d75' in item for item in cmake_calls))
        stations = [shlex.split(line.split('command: ', 1)[1]) for line in result.stdout.splitlines()
                    if '地面站 command: ' in line]
        self.assertEqual(len(stations), 2)
        for number, command in enumerate(stations, 1):
            self.assertTrue(any('/aisheng-d65/ground_station/main.py' in part for part in command))
            self.assertFalse(any('aisheng-d75' in part for part in command))
            self.assertEqual(self.option(command, '--control-port'), str(8000 + number))
            self.assertEqual(self.option(command, '--forward-port'), str(9099 + number))
            self.assertEqual(self.option(command, '--binary-forward-port'), str(8999 + number))
            self.assertEqual(self.option(command, '--rtsp-url'), f'rtsp://192.0.2.56:8554/aisheng_d65_{number}')
        rows = self.runtime.joinpath('interfaces.tsv').read_text().splitlines()
        self.assertEqual(
            rows[0].split('\t'),
            ['aircraft_id', 'model', 'mavsdk_udp', 'control_tcp', 'aisheng_binary_udp',
             'json_forward_udp', 'rtsp_url'],
        )
        self.assertEqual(len(rows), 3)
        self.assertIn('rtsp://192.0.2.56:8554/aisheng_d65_1', rows[1])
        self.assertIn('rtsp://192.0.2.56:8554/aisheng_d65_2', rows[2])
        bridge_calls = [row['argv'] for row in self.calls('px4-aisheng_udp_bridge')
                        if 'start' in row['argv']]
        self.assertEqual(
            [(self.option(argv, '--instance'), self.option(argv, '-p')) for argv in bridge_calls],
            [('0', '9000'), ('1', '9001')],
        )
        checked_ports = {row['argv'][1] for row in self.calls('port_bind')}
        self.assertTrue({8001, 8002, 9000, 9001, 7001, 7002, 8554} <= checked_ports)
        self.assertNotIn(8555, checked_ports)
        self.assertEqual(len(self.calls('port_bind')), len(self.calls('port_close')))

    def test_two_hf2603_aircraft_isolate_paths_rtsp_and_ports(self):
        result = self.start(MODELS[5], extra=('-n', '2', '--gui'))
        gateways = self.commands('main.py')
        self.assertEqual(len(gateways), 2)
        for number, gateway in enumerate(gateways, 1):
            index = number - 1
            self.assertTrue(any('/hf-2603/gateway/main.py' in part for part in gateway))
            self.assertFalse(any('aisheng' in part for part in gateway))
            self.assertEqual(self.option(gateway, '--control-port'), str(8001 + index))
            self.assertEqual(self.option(gateway, '--topic-prefix'), f'/uav_{number}/pod')
            self.assertEqual(self.option(gateway, '--video-port'), str(7001 + index))
            self.assertIn('--external-rtsp', gateway)
            self.assertEqual(self.option(gateway, '--rtsp-port'), '8554')
            self.assertEqual(self.option(gateway, '--rtsp-mount'), f'/hf_2603_{number}')
        rtsp_servers = self.commands('rtsp_server.py')
        self.assertEqual(len(rtsp_servers), 1)
        self.assertTrue(any('/hf-2603/gateway/rtsp_server.py' in part for part in rtsp_servers[0]))
        streams = [rtsp_servers[0][idx + 1] for idx, part in enumerate(rtsp_servers[0]) if part == '--stream']
        self.assertEqual(streams, ['/hf_2603_1:7001', '/hf_2603_2:7002'])
        cmake_calls = [' '.join(row['argv']) for row in self.calls('cmake')]
        self.assertTrue(any('models/gimbals/hf-2603/controller' in item for item in cmake_calls))
        rows = self.runtime.joinpath('interfaces.tsv').read_text().splitlines()
        self.assertEqual(
            rows[0].split('\t'),
            ['aircraft_id', 'model', 'mavsdk_udp', 'control_tcp', 'hf2603_binary_udp',
             'json_forward_udp', 'rtsp_url'],
        )
        bridge_calls = [row['argv'] for row in self.calls('px4-hf2603_udp_bridge')
                        if 'start' in row['argv']]
        self.assertEqual(
            [(self.option(argv, '--instance'), self.option(argv, '-p')) for argv in bridge_calls],
            [('0', '9000'), ('1', '9001')],
        )

    def test_missing_zhongke_bridge_triggers_sitl_build(self):
        (self.px4/'build/px4_sitl_default/bin/px4-zhongke_udp_bridge').unlink()
        self.start()
        self.assertEqual(len(self.calls('make')),1)
        self.assertIn('px4_sitl_default',self.calls('make')[0]['argv'])
        self.assertTrue(self.calls('px4-zhongke_udp_bridge'))

    def test_default_model_and_no_argument_stop_keep_public_contract(self):
        result = self.run_script(argv=['--advertise-host','192.0.2.56'])
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertIn('/rocket_two_axis_pod/',self.commands('generate_dynamic_model.py')[0][0])
        result = self.run_script('stop.sh',argv=['--aircraft-model',MODELS[2]])
        self.assertEqual(result.returncode,2,result.stdout+result.stderr)

    def test_removed_options_and_unsupported_tracking_fail_before_any_probe(self):
        options = [('--config','x'),('--udp-base','1234'),('--rtsp-base','1234'),
                   ('--runtime-dir','x'),('--partition','x'),('--prepare-only',),('--no-video',),
                   ('--tracking-backend','csrt')]
        for argv in options:
            with self.subTest(argv=argv):
                result = self.run_script(argv=['--aircraft-model',MODELS[2],*argv])
                self.assertEqual(result.returncode,2,result.stdout+result.stderr)
                self.assertFalse(self.calls())

    def test_existing_process_rejects_without_killing_it(self):
        self.add_fake_proc(990001, ['gz', 'sim', '-r', '-s', str(self.runtime/'world.sdf')],
                           {'GZ_PARTITION': 'px4_scenario_02_rocket_two_axis_pod'})
        result = self.run_script(argv=['--aircraft-model', MODELS[2]])
        self.assertEqual(result.returncode, 1)
        self.assertIn('px4_scenario_02_rocket_two_axis_pod', result.stderr)
        self.assertIn('stop.sh', result.stderr)
        self.assertFalse(self.calls('pgrep'))
        self.assertFalse(self.calls('kill'))
        self.assertFalse(self.calls('setsid'))

    def test_foreign_slot_b_does_not_block_start_and_all_models_probe_px4_ports(self):
        for model in MODELS:
            with self.subTest(model=model):
                self.reset_invocation()
                slot_b_pids = self.seed_foreign_slot_b()
                result = self.start(model, extra=('--offline', '-n', '2'))
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertEqual(self.runtime.joinpath('partition').read_text().strip(),
                                 'px4_scenario_02_rocket_two_axis_pod')
                checked_ports = {row['argv'][1] for row in self.calls('port_bind')}
                self.assertTrue({14280, 14281, 18570, 18571, 14580, 14581, 13030, 13031, 9000, 9001, 8554} <= checked_ports)
                self.assertFalse(self.calls('pgrep'))
                for pid in slot_b_pids:
                    self.assertTrue((self.proc / str(pid)).exists())

    def test_foreign_slot_a_px4_instance_and_lock_reject_without_killing(self):
        # 情况 1：外部槽位 A 的 PX4 占用 instance 0。
        self.add_fake_proc(880001, ['/home/aeroarx/lyh/px4-sim-41/PX4-Autopilot/build/px4_sitl_default/bin/px4',
                                    '-i', '0'], {'GZ_PARTITION': 'px4_slot_a_1234'})
        result = self.run_script(argv=['--aircraft-model', MODELS[1], '--offline'])
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn('instance=0', result.stderr)
        self.assertIn('px4_slot_a_1234', result.stderr)
        self.assertNotIn('stop.sh', result.stderr)
        self.assertFalse(self.calls('kill'))
        self.assertFalse(self.calls('setsid'))

        # 情况 2：/tmp/px4_lock-0 被外部进程持有 flock（即使 proc 中无条目）。
        self.reset_invocation()
        lock_file = self.locks / 'px4_lock-0'
        ready_file = self.root / 'lock_ready'
        holder = subprocess.Popen([
            sys.executable, '-c',
            'import fcntl, sys, time; f=open(sys.argv[1],"w+"); '
            'fcntl.lockf(f, fcntl.LOCK_EX|fcntl.LOCK_NB); '
            'open(sys.argv[2],"w").close(); time.sleep(30)',
            str(lock_file), str(ready_file),
        ])
        try:
            deadline = time.monotonic() + 5
            while not ready_file.exists() and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertTrue(ready_file.exists())
            result = self.run_script(argv=['--aircraft-model', MODELS[1], '--offline'])
            self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
            self.assertIn('px4_lock-0', result.stderr)
            self.assertFalse(self.calls('setsid'))
        finally:
            holder.terminate()
            holder.wait(timeout=3)

    def test_tcp_time_wait_allows_two_aircraft_and_closes_every_probe(self):
        cases = ((MODELS[0], (8554,)),
                 (MODELS[1], (8001, 8002, 8554)),
                 (MODELS[2], (8554,)),
                 (MODELS[3], (8001, 8002, 8554)),
                 (MODELS[4], (8001, 8002, 8554)))
        for model, ports in cases:
            with self.subTest(model=model):
                self.reset_invocation()
                env = dict(self.env, FIXTURE_TIME_WAIT_PORTS=','.join(map(str, ports)))
                result = self.run_script(argv=['--aircraft-model', model, '-n', '2'], env=env)
                self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                self.assertEqual([row['argv'][0] for row in self.calls('port_time_wait')],
                                 list(ports))
                self.assertEqual(len(self.calls('port_bind')), len(self.calls('port_close')))
                self.assertTrue(self.calls('setsid'))
                # UDP 端口保持独占检查，不能启用地址复用。
                self.assertFalse(any(row['argv'][0] == 2 for row in self.calls('port_option')))

    def test_occupied_port_rejects_before_start_and_closes_every_probe(self):
        cases = ((MODELS[0], '8554', 'TCP'),
                 (MODELS[0], '14580', 'UDP'),
                 (MODELS[1], '14280', 'UDP'),
                 (MODELS[2], '8881', 'UDP'), (MODELS[2], '9001', 'UDP'),
                 (MODELS[1], '8001', 'TCP'), (MODELS[1], '8002', 'TCP'),
                 (MODELS[1], '8554', 'TCP'), (MODELS[2], '8554', 'TCP'),
                 (MODELS[3], '8554', 'TCP'), (MODELS[3], '8002', 'TCP'),
                 (MODELS[4], '8001', 'TCP'), (MODELS[4], '8554', 'TCP'))
        for model, port, protocol in cases:
            with self.subTest(model=model, port=port, protocol=protocol):
                self.reset_invocation()
                env = dict(self.env,FIXTURE_OCCUPIED_PORT=port)
                result = self.run_script(argv=['--aircraft-model',model,'-n','2'],env=env)
                self.assertEqual(result.returncode,1,result.stdout+result.stderr)
                self.assertIn(f'{protocol} 端口 {port} 已被使用', result.stderr)
                self.assertEqual(len(self.calls('port_bind')),len(self.calls('port_close')))
                self.assertFalse(self.calls('setsid'))
                self.assertFalse(self.calls('kill'))

    def test_dead_gateway_with_ready_log_runs_scoped_cleanup_preserving_slot_b(self):
        # 已退出网关即使留下就绪日志也必须失败；失败回滚只能停止本场景进程，绝不误杀槽位 B。
        slot_b_pids = self.seed_foreign_slot_b()
        env = dict(self.env,FIXTURE_FAIL_GATEWAY='1')
        result = self.run_script(argv=['--aircraft-model',MODELS[2]],env=env)
        self.assertEqual(result.returncode,1,result.stdout+result.stderr)
        self.assertIn('清理已启动的进程',result.stderr)
        self.assertFalse(self.runtime.exists())
        term_targets = {int(row['argv'][-1].lstrip('-')) for row in self.calls('kill') if row['argv'][0] == '-TERM'}
        self.assertTrue(term_targets)
        self.assertTrue(term_targets.isdisjoint(slot_b_pids))
        for pid in slot_b_pids:
            self.assertTrue((self.proc / str(pid)).exists())

    def test_jielian_mount_pitch_deg_validation_and_forwarding(self):
        self.reset_invocation()
        bad_model = self.run_script('start.sh', ('--aircraft-model', 'rocket_aisheng_d65', '--offline', '--mount-pitch-deg', '45'))
        self.assertEqual(bad_model.returncode, 2)
        self.assertIn('--mount-pitch-deg 仅支持', bad_model.stderr)

        for bad in ('-1', '90.1', 'abc'):
            with self.subTest(bad=bad):
                self.reset_invocation()
                result = self.run_script('start.sh', ('--aircraft-model', 'rocket_jielian_a2416a', '--offline', '--mount-pitch-deg', bad))
                self.assertEqual(result.returncode, 2)

        self.reset_invocation()
        ok = self.start('rocket_jielian_a2416a', extra=('--offline', '--mount-pitch-deg', '45'))
        self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)
        self.assertEqual((self.runtime / 'aircraft_model').read_text(encoding='utf-8').strip(), 'rocket_jielian_a2416a')
        self.assertEqual((self.runtime / 'mount_pitch_deg').read_text(encoding='utf-8').strip(), '45')
        self.assertIn('捷联安装俯仰角：45°', ok.stdout)
        gen_calls = [row['argv'] for row in self.calls('python3') if any('generate_dynamic_model.py' in arg for arg in row['argv'])]
        self.assertTrue(gen_calls, '应调用动态模型生成器')
        self.assertIn('--mount-pitch-deg', gen_calls[0])
        idx = gen_calls[0].index('--mount-pitch-deg')
        self.assertEqual(gen_calls[0][idx + 1], '45')

    def test_aircraft_ids_single_and_subset_isolation_and_validation(self):
        for bad_args in (
            ('-n', '2', '--aircraft-ids', '2'),
            ('--aircraft-ids', '0'),
            ('--aircraft-ids', '11'),
            ('--aircraft-ids', '2,2'),
            ('--aircraft-ids', ',2'),
            ('--aircraft-ids', '2,'),
            ('--aircraft-ids', '2,,4'),
            ('--aircraft-ids', '2', '--target-sysid', '1'),
            ('--aircraft-ids', '2', '--target-sysid', '2'),
        ):
            with self.subTest(bad_args=bad_args):
                self.reset_invocation()
                bad = self.run_script('start.sh', ('--aircraft-model', 'rocket_jielian_a2416a', '--offline', *bad_args))
                self.assertEqual(bad.returncode, 2)
                self.assertFalse(self.calls('setsid'))

        # 外部槽位占用 instance=0 与 px4_lock-0 不应阻塞单独启动 2 号机（instance=1）
        self.reset_invocation()
        foreign_env = {'GZ_PARTITION': 'foreign_slot_partition'}
        self.add_fake_proc(770001, ['/other/build/px4_sitl_default/bin/px4', '-i', '0'], foreign_env)
        lock0 = self.locks / 'px4_lock-0'
        ready_file = self.root / 'lock0_ready'
        holder = subprocess.Popen([
            sys.executable, '-c',
            'import fcntl, sys, time; f=open(sys.argv[1],"w+"); '
            'fcntl.lockf(f, fcntl.LOCK_EX|fcntl.LOCK_NB); '
            'open(sys.argv[2],"w").close(); time.sleep(30)',
            str(lock0), str(ready_file),
        ])
        try:
            deadline = time.monotonic() + 5
            while not ready_file.exists() and time.monotonic() < deadline:
                time.sleep(0.02)
            self.assertTrue(ready_file.exists())
            ok = self.run_script('start.sh', (
                '--aircraft-model', 'rocket_jielian_a2416a', '--offline',
                '--aircraft-ids', '2', '--mount-pitch-deg', '45',
            ))
        finally:
            holder.terminate()
            holder.wait(timeout=3)
        self.assertEqual(ok.returncode, 0, ok.stdout + ok.stderr)
        self.assertEqual((self.runtime / 'count').read_text().strip(), '1')
        self.assertEqual((self.runtime / 'aircraft_ids').read_text().strip(), '2')
        self.assertIn('编号：2', ok.stdout)
        rows = (self.runtime / 'interfaces.tsv').read_text().splitlines()
        self.assertEqual(len(rows), 2)
        self.assertIn('2\trocket_jielian_a2416a_2\t14581\t8002\t9001\t9101\t', rows[1])
        checked = {row['argv'][1] for row in self.calls('port_bind')}
        self.assertTrue({14581, 14281, 18571, 13031, 9001, 8002, 7002, 8554} <= checked)
        self.assertTrue({14580, 14280, 18570, 13030, 9000, 8001, 7001}.isdisjoint(checked))
        px4_calls = [row['argv'] for row in self.calls('setsid') if any(arg.endswith('/bin/px4') for arg in row['argv']) and not any('collision_manager.py' in arg for arg in row['argv'])]
        self.assertEqual(len(px4_calls), 1)
        self.assertEqual(px4_calls[0][px4_calls[0].index('-i') + 1], '1')
        cm_calls = [row['argv'] for row in self.calls('setsid') if any('collision_manager.py' in arg for arg in row['argv'])]
        self.assertEqual(len(cm_calls), 1)
        self.assertIn('--aircraft-ids', cm_calls[0])
        self.assertEqual(cm_calls[0][cm_calls[0].index('--aircraft-ids') + 1], '2')
        rtsp_calls = [row['argv'] for row in self.calls('setsid') if any('rtsp_server.py' in arg for arg in row['argv'])]
        self.assertEqual(len(rtsp_calls), 1)
        self.assertIn('/jielian_a2416a_2:7002', rtsp_calls[0])
        self.assertNotIn('/jielian_a2416a_1:7001', rtsp_calls[0])

        # 非连续多机子集 4,2 规范化为 2,4
        self.reset_invocation()
        subset = self.run_script('start.sh', (
            '--aircraft-model', 'rocket_jielian_a2416a', '--offline', '--aircraft-ids', '4,2',
        ))
        self.assertEqual(subset.returncode, 0, subset.stdout + subset.stderr)
        self.assertEqual((self.runtime / 'count').read_text().strip(), '2')
        self.assertEqual((self.runtime / 'aircraft_ids').read_text().strip(), '2,4')
        rows = (self.runtime / 'interfaces.tsv').read_text().splitlines()
        self.assertEqual(len(rows), 3)
        self.assertTrue(rows[1].startswith('2\trocket_jielian_a2416a_2\t14581\t8002\t9001\t'))
        self.assertTrue(rows[2].startswith('4\trocket_jielian_a2416a_4\t14583\t8004\t9003\t'))

    def test_stop_discovers_own_zhongke_and_rtsp_by_partition_and_escalates(self):
        own_env = {'GZ_PARTITION': 'px4_scenario_02_rocket_two_axis_pod'}
        slot_b_pids = self.seed_foreign_slot_b()
        (self.runtime/'pids').mkdir(parents=True)
        (self.runtime/'pids/gateway.pid').write_text('990001\n')
        self.add_fake_proc(990001, ['python3', str(self.assets/'models/gimbals/zhongke-d80/controller/service/gimbal_bridge.py')], own_env)
        self.add_fake_proc(990002, ['python3', str(self.assets/'models/gimbals/zhongke-d80/controller/service/rtsp_relay.py'), '--port', '8554'], own_env)
        env = dict(self.env,FIXTURE_STOP='1',FIXTURE_STUBBORN='1')
        result = self.run_script('stop.sh',env=env)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertFalse(self.calls('pgrep'))
        term_targets = [int(row['argv'][-1].lstrip('-')) for row in self.calls('kill') if row['argv'][0] == '-TERM']
        kill_targets = [int(row['argv'][-1].lstrip('-')) for row in self.calls('kill') if row['argv'][0] == '-KILL']
        self.assertEqual(sorted(term_targets), [990001, 990002], '重复的 PID 文件与分区扫描结果应去重')
        self.assertEqual(sorted(kill_targets), [990001, 990002])
        self.assertTrue(set(term_targets).isdisjoint(slot_b_pids))
        for pid in slot_b_pids:
            self.assertTrue((self.proc / str(pid)).exists())


@unittest.skipUnless((ASSETS/'assembledmodels/rocket_zhongke_d80/tools/generate_dynamic_model.py').exists(),
                     '需要同级资产仓进行真实离线 world 集成验证')
class PreparedWorldTests(unittest.TestCase):
    def test_real_generator_cli_preserves_identity_and_hash_through_world_preparation(self):
        source_ini = ASSETS/'models/gimbals/zhongke-d80/parameters.ini'
        original_ini = source_ini.read_bytes()
        targets = [
            'rocket_zhongke_d80_1', 'rocket_zhongke_d80_2',
            'xiaomotuo', 'xiaomotuo_2', 'xiaomotuo_3', 'xiaomotuo_4',
            'xiaobianfu', 'xiaobianfu_2', 'xiaobianfu_3', 'xiaobianfu_4',
        ]
        generator = ASSETS/'assembledmodels/rocket_zhongke_d80/tools/generate_dynamic_model.py'
        with tempfile.TemporaryDirectory(prefix='scenario02-world-') as directory:
            root = Path(directory)
            model_args = []
            manifests = []
            for number in (1,2):
                output = root/f'generated/aircraft_{number}/rocket_zhongke_d80'
                command = [sys.executable,str(generator),'--output-dir',str(output),
                           '--model',f'rocket_zhongke_d80_{number}','--aircraft-id',str(number),
                           '--world',WORLD,'--topic-prefix',f'/uav_{number}/pod',
                           '--udp-bind','0.0.0.0','--udp-port',str(8879+number),
                           '--rtsp-bind','0.0.0.0','--rtsp-port','8554',
                           '--rtsp-mount',f'/zhongke_d80_{number}']
                for target in targets:
                    command += ['--target-name',target]
                result = subprocess.run(command,text=True,capture_output=True,timeout=60)
                self.assertEqual(result.returncode,0,result.stdout+result.stderr)
                manifests.append(json.loads((output/'manifest.json').read_text()))
                model_args += ['--model',str(number),str(output/'model.sdf')]
            world_path = root/'run/world.sdf'
            result = subprocess.run([sys.executable,str(HERE/'prepare_world.py'),
                '--source-world',str(ASSETS/f'worlds/{WORLD}/world.sdf'),
                '--output',str(world_path),'--model-basename','rocket_zhongke_d80',
                '--target-control',*model_args],text=True,capture_output=True,timeout=60)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            world = ET.parse(world_path).getroot().find('world')
            self.assertNotEqual(manifests[0]['config_hash'],manifests[1]['config_hash'])
            for number, manifest in enumerate(manifests,1):
                model = world.find(f"model[@name='rocket_zhongke_d80_{number}']")
                self.assertIsNotNone(model)
                plugin = model.find("plugin[@name='zhongke_d80::GimbalController']")
                self.assertEqual(plugin.findtext('model_name'),f'rocket_zhongke_d80_{number}')
                self.assertEqual(plugin.findtext('config_hash'),manifest['config_hash'])
                self.assertEqual([item.text for item in plugin.findall('sim_truth_target_name')],targets)
                self.assertEqual(plugin.findtext('command_topic'),f'/uav_{number}/pod/command')
                self.assertEqual(plugin.findtext('telemetry_topic'),f'/uav_{number}/pod/telemetry')
                self.assertEqual(model.findtext("link[@name='camera_link']/sensor[@name='camera']/topic"),
                                 f'/uav_{number}/pod/image')
                marker = world.find(f"model[@name='POD_LOCATION_MARKER_{number}']")
                self.assertIsNotNone(marker)
                self.assertFalse(marker.findall('.//collision'))
            self.assertEqual(source_ini.read_bytes(),original_ini)
            self.assertFalse(list(root.rglob('*.ini')))

    @unittest.skipUnless((ASSETS/'assembledmodels/rocket_aisheng_d65/tools/generate_dynamic_model.py').exists(),
                         '需要同级资产仓的 rocket_aisheng_d65 动态生成器')
    def test_real_aisheng_d65_generator_preserves_limits_and_controller_through_world_preparation(self):
        import math
        targets = [
            'rocket_aisheng_d65_1', 'rocket_aisheng_d65_2',
            'xiaomotuo', 'xiaomotuo_2', 'xiaomotuo_3', 'xiaomotuo_4',
            'xiaobianfu', 'xiaobianfu_2', 'xiaobianfu_3', 'xiaobianfu_4',
        ]
        generator = ASSETS/'assembledmodels/rocket_aisheng_d65/tools/generate_dynamic_model.py'
        with tempfile.TemporaryDirectory(prefix='scenario02-world-d65-') as directory:
            root = Path(directory)
            model_args = []
            for number in (1, 2):
                output = root/f'generated/aircraft_{number}/rocket_aisheng_d65'
                command = [sys.executable, str(generator), '--output-dir', str(output),
                           '--topic-prefix', f'/uav_{number}/pod']
                result = subprocess.run(command, text=True, capture_output=True, timeout=60)
                self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                model_args += ['--model', str(number), str(output/'model.sdf')]
            world_path = root/'run/world.sdf'
            result = subprocess.run([sys.executable, str(HERE/'prepare_world.py'),
                '--source-world', str(ASSETS/f'worlds/{WORLD}/world.sdf'),
                '--output', str(world_path), '--model-basename', 'rocket_aisheng_d65',
                '--target-control', *model_args], text=True, capture_output=True, timeout=60)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
            world = ET.parse(world_path).getroot().find('world')
            for number in (1, 2):
                model = world.find(f"model[@name='rocket_aisheng_d65_{number}']")
                self.assertIsNotNone(model)
                plugin = model.find("plugin[@name='aisheng_d65::GimbalController']")
                self.assertIsNotNone(plugin)
                self.assertEqual(plugin.get('filename'), 'gz-aisheng-d65-controller')
                self.assertEqual(plugin.findtext('tracking_backend'), 'sim_truth')
                self.assertEqual([item.text for item in plugin.findall('sim_truth_target_name')], targets)
                self.assertEqual(plugin.findtext('command_topic'), f'/uav_{number}/pod/command')
                self.assertEqual(plugin.findtext('telemetry_topic'), f'/uav_{number}/pod/telemetry')
                yaw_joint = model.find("joint[@name='yaw_joint']/axis/limit")
                pitch_joint = model.find("joint[@name='pitch_joint']/axis/limit")
                self.assertAlmostEqual(math.degrees(float(yaw_joint.findtext('lower'))), -110.0, places=3)
                self.assertAlmostEqual(math.degrees(float(yaw_joint.findtext('upper'))), 110.0, places=3)
                self.assertAlmostEqual(math.degrees(float(pitch_joint.findtext('lower'))), -85.0, places=3)
                self.assertAlmostEqual(math.degrees(float(pitch_joint.findtext('upper'))), 25.0, places=3)


    @unittest.skipUnless((ASSETS/'assembledmodels/rocket_hf_2603/tools/generate_dynamic_model.py').exists(),
                         '需要同级资产仓的 rocket_hf_2603 动态生成器')
    def test_real_hf2603_generator_preserves_limits_and_controller_through_world_preparation(self):
        import math
        targets = [
            'rocket_hf_2603_1', 'rocket_hf_2603_2',
            'xiaomotuo', 'xiaomotuo_2', 'xiaomotuo_3', 'xiaomotuo_4',
            'xiaobianfu', 'xiaobianfu_2', 'xiaobianfu_3', 'xiaobianfu_4',
        ]
        generator = ASSETS/'assembledmodels/rocket_hf_2603/tools/generate_dynamic_model.py'
        with tempfile.TemporaryDirectory(prefix='scenario02-world-hf2603-') as directory:
            root = Path(directory)
            model_args = []
            for number in (1, 2):
                output = root/f'generated/aircraft_{number}/rocket_hf_2603'
                command = [sys.executable, str(generator), '--output-dir', str(output),
                           '--topic-prefix', f'/uav_{number}/pod']
                result = subprocess.run(command, text=True, capture_output=True, timeout=60)
                self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                model_args += ['--model', str(number), str(output/'model.sdf')]
            world_path = root/'run/world.sdf'
            result = subprocess.run([sys.executable, str(HERE/'prepare_world.py'),
                '--source-world', str(ASSETS/f'worlds/{WORLD}/world.sdf'),
                '--output', str(world_path), '--model-basename', 'rocket_hf_2603',
                '--target-control', *model_args], text=True, capture_output=True, timeout=60)
            self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
            world = ET.parse(world_path).getroot().find('world')
            for number in (1, 2):
                model = world.find(f"model[@name='rocket_hf_2603_{number}']")
                self.assertIsNotNone(model)
                plugin = model.find("plugin[@name='hf_2603::GimbalController']")
                self.assertIsNotNone(plugin)
                self.assertEqual(plugin.get('filename'), 'gz-hf-2603-controller')
                self.assertEqual(plugin.findtext('tracking_backend'), 'sim_truth')
                self.assertEqual(plugin.findtext('truth_max_range_m'), '500')
                self.assertEqual([item.text for item in plugin.findall('sim_truth_target_name')], targets)
                yaw_joint = model.find("joint[@name='yaw_joint']/axis/limit")
                pitch_joint = model.find("joint[@name='pitch_joint']/axis/limit")
                self.assertAlmostEqual(math.degrees(float(yaw_joint.findtext('lower'))), -13.0, places=3)
                self.assertAlmostEqual(math.degrees(float(yaw_joint.findtext('upper'))), 13.0, places=3)
                self.assertAlmostEqual(math.degrees(float(pitch_joint.findtext('lower'))), -13.0, places=3)
                self.assertAlmostEqual(math.degrees(float(pitch_joint.findtext('upper'))), 13.0, places=3)


if __name__ == '__main__':
    unittest.main()
