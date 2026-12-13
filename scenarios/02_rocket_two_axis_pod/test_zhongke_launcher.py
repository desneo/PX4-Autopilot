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
import unittest
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ASSETS = HERE.parents[1].parent / 'px4-gazebo-assets'
WORLD = 'geo_32_217857_119_105878'
MODELS = ('rocket_two_axis_pod', 'rocket_aisheng_d75', 'rocket_zhongke_d80',
          'rocket_jielian_a2416a', 'rocket_aisheng_d65')
LEGACY_MODELS = MODELS[:4]
RUNTIME_ENTRIES = HERE.parents[1] / 'Tools/simulation/simulink_cj/runtime'
PASSTHROUGH_TOOLS = ('dirname', 'realpath', 'find', 'rm', 'mkdir', 'cat', 'sort')
LEGACY_BASELINE = '883925eba2'

# 所有外部进程、端口检测及 kill 均被截获；shell 分支、参数和清理流程保持真实。
TOOL = r'''import json, os, pathlib, sys, time, types
name = pathlib.Path(sys.argv[0]).name
args = sys.argv[1:]
root = pathlib.Path(os.environ['FIXTURE_ROOT'])
log = root / 'calls.jsonl'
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
    if args[0] == '-0':
        # 等待就绪时模拟进程存在；停止时使用独立模拟存活状态。
        failed = root/'failed_pid'
        if failed.exists() and args[-1] == failed.read_text(): sys.exit(1)
        stopping = os.environ.get('FIXTURE_STOP') or (root/'stopping').exists()
        sys.exit(0 if alive.exists() or not stopping else 1)
    if args[0] in ('-TERM','-KILL'):
        if args[0] == '-KILL' or not os.environ.get('FIXTURE_STUBBORN'):
            alive.unlink(missing_ok=True)
elif name in ('pkill','killall','pidof','ps'):
    # 即使待测脚本误进入额外进程管理路径，也只能操作替身。
    sys.exit(0)
elif name == 'sleep':
    time.sleep(0.01)
elif name == 'setsid':
    (root/'started').touch()
    fail = os.environ.get('FIXTURE_FAIL_GATEWAY')
    if fail and any('zhongke-d80/controller/service/gimbal_bridge.py' in part for part in args):
        (root/'failed_pid').write_text(str(os.getpid()))
        print('中科网关启动\n中科RTSP已启动\n测试网关启动失败', flush=True)
    else:
        print('Startup script returned successfully\n遥测/指令服务\n网关启动\nRTSP 视频：\n中科网关启动\n中科RTSP已启动\nRTSP 服务已启动\nA2416A网关：\nA2416A H.264视频：\nA2416A RTSP服务：\n靶机管理服务已就绪\n雷达管理服务已就绪\n碰撞致损服务已就绪', flush=True)
elif name.startswith('px4-'):
    runtime = pathlib.Path(os.environ['TMPDIR'])/'px4-scenarios/02_rocket_two_axis_pod'
    if 'start' in args:
        instance = int(value('--instance'))
        with (runtime/f'logs/px4_{instance+1}.log').open('a') as stream:
            stream.write('listening for Aisheng JSON on UDP 0.0.0.0:'+value('-p')+'\n')
            stream.write('艾晟原始遥测接收已就绪 UDP 0.0.0.0:'+value('-p')+'\n')
            stream.write('中科原始遥测接收已就绪 UDP 0.0.0.0:'+value('-p')+'\n')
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
        for component in ('two_axis_pod','aisheng-d75','aisheng-d65','zhongke-d80'):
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
        for name in ('px4','px4-dyt_udp_bridge','px4-aisheng_udp_bridge','px4-zhongke_udp_bridge'):
            self.executable(self.px4/f'build/px4_sitl_default/bin/{name}',
                            '#!'+sys.executable+'\n'+TOOL)
        (self.px4/'build/px4_sitl_default/etc/init.d-posix/airframes').mkdir(parents=True)
        bash_env = self.root/'bash_env'
        bash_env.write_text('kill() { "$FIXTURE_BIN/kill" "$@"; }\n')
        self.env = dict(os.environ, FIXTURE_ROOT=str(self.root), FIXTURE_BIN=str(self.bin),
                        BASH_ENV=str(bash_env), TMPDIR=str(self.root/'tmp'),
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

    def reset_invocation(self):
        for name in ('started', 'stopping', 'alive', 'failed_pid', 'calls.jsonl'):
            (self.root/name).unlink(missing_ok=True)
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

    def test_default_stop_matches_legacy_with_and_without_processes(self):
        baseline = self.baseline_script('stop.sh')
        path = self.scene/'stop.sh'
        current = path.read_text()
        shutil.rmtree(self.cj_runtime)
        for running in (False, True):
            expected = None
            variants = [('baseline', ()), ('default', ())]
            for variant, argv in variants:
                with self.subTest(running=running, variant=variant):
                    self.reset_invocation()
                    self.seed_protected_runtime()
                    if running:
                        (self.root/'started').touch()
                        (self.root/'alive').touch()
                    else:
                        shutil.rmtree(self.runtime/'pids')
                    path.write_text(baseline if variant == 'baseline' else current)
                    try:
                        result = self.run_script('stop.sh', argv,
                            env=dict(self.env, FIXTURE_STOP='1', FIXTURE_STUBBORN='1'))
                    finally:
                        path.write_text(current)
                    self.assertEqual(result.returncode, 0, result.stdout+result.stderr)
                    calls = self.calls()
                    if variant == 'baseline':
                        # 同步加入 two_axis_pod 共享 RTSP 中继与 aisheng-d65 全局进程搜索项；其余停止行为与基线一致。
                        zk_index = next(
                            idx for idx, row in enumerate(calls)
                            if row['tool'] == 'pgrep'
                            and '[z]hongke-d80/controller/service/rtsp_relay[.]py' in row['argv']
                        )
                        calls.insert(zk_index, {
                            'tool': 'pgrep',
                            'argv': ['-f', '[t]wo_axis_pod/controller/service/rtsp_relay[.]py'],
                            'partition': None, 'server_config': None, 'system_plugin_path': None,
                        })
                        d75_index = next(
                            idx for idx, row in enumerate(calls)
                            if row['tool'] == 'pgrep'
                            and '[a]isheng-d75/gateway/(main|video_worker|rtsp_server)[.]py' in row['argv']
                        )
                        calls.insert(d75_index + 1, {
                            'tool': 'pgrep',
                            'argv': ['-f', '[a]isheng-d65/gateway/(main|video_worker|rtsp_server)[.]py'],
                            'partition': None, 'server_config': None, 'system_plugin_path': None,
                        })
                    snapshot = (result.stdout, result.stderr, calls, self.runtime.exists(),
                                (self.root/'alive').exists())
                    if expected is None:
                        expected = snapshot
                    else:
                        self.assertEqual(snapshot, expected)
                    self.assertFalse(self.runtime.exists())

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
                (self.root/'started').unlink(missing_ok=True)
                (self.root/'stopping').unlink(missing_ok=True)
                (self.root/'calls.jsonl').unlink(missing_ok=True)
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
                (self.root/'started').unlink(missing_ok=True)
                (self.root/'stopping').unlink(missing_ok=True)
                (self.root/'calls.jsonl').unlink(missing_ok=True)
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
        bridges = ('dyt_udp_bridge','aisheng_udp_bridge','zhongke_udp_bridge','aisheng_udp_bridge','aisheng_udp_bridge')
        ports = (8770,8001,8880,8001,8001)
        for model, bridge, port in zip(MODELS, bridges, ports):
            with self.subTest(model=model):
                (self.root/'started').unlink(missing_ok=True)
                (self.root/'calls.jsonl').unlink(missing_ok=True)
                extra = ('--tracking-backend','csrt') if model in ('rocket_two_axis_pod','rocket_aisheng_d75','rocket_aisheng_d65') else ()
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
                if model in ('rocket_aisheng_d75', 'rocket_aisheng_d65'):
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
        env = dict(self.env, FIXTURE_EXISTING='1')
        result = self.run_script(argv=['--aircraft-model',MODELS[2]],env=env)
        self.assertEqual(result.returncode,1)
        self.assertTrue(self.calls('pgrep'))
        self.assertFalse(self.calls('kill'))
        self.assertFalse(self.calls('setsid'))

    def test_tcp_time_wait_allows_two_aircraft_and_closes_every_probe(self):
        cases = ((MODELS[0], (8554,)),
                 (MODELS[1], (8001, 8002, 8554)),
                 (MODELS[2], (8554,)),
                 (MODELS[3], (8001, 8002, 8554)),
                 (MODELS[4], (8001, 8002, 8554)))
        for model, ports in cases:
            with self.subTest(model=model):
                (self.root/'started').unlink(missing_ok=True)
                (self.root/'calls.jsonl').unlink(missing_ok=True)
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
                 (MODELS[2], '8881', 'UDP'), (MODELS[2], '9001', 'UDP'),
                 (MODELS[1], '8001', 'TCP'), (MODELS[1], '8002', 'TCP'),
                 (MODELS[1], '8554', 'TCP'), (MODELS[2], '8554', 'TCP'),
                 (MODELS[3], '8554', 'TCP'), (MODELS[3], '8002', 'TCP'),
                 (MODELS[4], '8001', 'TCP'), (MODELS[4], '8554', 'TCP'))
        for model, port, protocol in cases:
            with self.subTest(model=model, port=port, protocol=protocol):
                (self.root/'calls.jsonl').unlink(missing_ok=True)
                env = dict(self.env,FIXTURE_OCCUPIED_PORT=port)
                result = self.run_script(argv=['--aircraft-model',model,'-n','2'],env=env)
                self.assertEqual(result.returncode,1,result.stdout+result.stderr)
                self.assertIn(f'{protocol} 端口 {port} 已被使用', result.stderr)
                self.assertEqual(len(self.calls('port_bind')),len(self.calls('port_close')))
                self.assertFalse(self.calls('setsid'))
                self.assertFalse(self.calls('kill'))

    def test_dead_gateway_with_ready_log_runs_global_cleanup(self):
        # 已退出网关即使留下就绪日志也必须失败；stop.sh 的 kill 仍由函数截获。
        env = dict(self.env,FIXTURE_FAIL_GATEWAY='1')
        result = self.run_script(argv=['--aircraft-model',MODELS[2]],env=env)
        self.assertEqual(result.returncode,1,result.stdout+result.stderr)
        self.assertIn('清理已启动的进程',result.stderr)
        self.assertFalse(self.runtime.exists())
        self.assertTrue(any(row['argv'][0] == '-TERM' for row in self.calls('kill')))

    def test_stop_discovers_zhongke_and_rtsp_globally_and_escalates(self):
        (self.root/'started').touch()
        (self.root/'alive').touch()
        (self.runtime/'pids').mkdir(parents=True)
        (self.runtime/'pids/gateway.pid').write_text('990001\n')
        env = dict(self.env,FIXTURE_STOP='1',FIXTURE_STUBBORN='1')
        result = self.run_script('stop.sh',env=env)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        patterns = '\n'.join(' '.join(row['argv']) for row in self.calls('pgrep'))
        self.assertIn('two_axis_pod/controller/service/rtsp_relay[.]py', patterns.replace('[t]', 't'))
        self.assertIn('zhongke',patterns.replace('[z]','z'))
        self.assertIn('rtsp',patterns)
        signals = [row['argv'][0] for row in self.calls('kill')]
        self.assertEqual(signals.count('-TERM'),1,'重复的全局搜索结果应去重')
        self.assertEqual(signals.count('-KILL'),1)
        self.assertFalse((self.root/'alive').exists())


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


if __name__ == '__main__':
    unittest.main()
