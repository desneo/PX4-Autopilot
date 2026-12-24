"""正式进程生命周期：仅启动本测试自建的exec/fork夹具，不启停Gazebo或既有场景。"""
import configparser
from contextlib import redirect_stderr
import io
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT.parent))
from runtime import launcher,lifecycle,model,stop


def wait_until(predicate,timeout=4):
    deadline=time.monotonic()+timeout
    while not predicate():
        if time.monotonic()>=deadline: raise AssertionError('本地夹具等待超时')
        time.sleep(.01)


class LifecycleTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(prefix='cj-life-')
        self.root=Path(self.temp.name)
        self.registry=lifecycle.Registry(self.root,'fixture_'+str(os.getpid()),'fixture',.15)

    def tearDown(self):
        self.registry.close('test_finished')
        self.temp.cleanup()

    def fixture(self,body):
        script=self.root/'fixture.py'
        script.write_text('import os,sys,time,subprocess\nfrom pathlib import Path\n'
                          f'root=Path({str(self.root)!r})\n'
                          '(root/"ready").touch()\n'
                          'while not (root/"release").exists(): time.sleep(.01)\n'+body)
        child=self.registry.spawn('fixture',[sys.executable,'-B',script])
        wait_until(lambda:(self.root/'ready').exists())
        return child,self.registry.data['processes'][-1]

    def test_exec_keeps_ownership_even_when_command_hash_changes(self):
        child,record=self.fixture('os.execv("/bin/sleep",["/bin/sleep","60"])\n')
        original=record['command_sha256']
        (self.root/'release').touch()
        wait_until(lambda:lifecycle.process_identity(child.pid)['command_sha256']!=original)
        self.assertTrue(lifecycle.identity_matches(record,self.registry.token))
        result=lifecycle.terminate_record(record,self.registry.token,.2,child)
        self.assertEqual(result['status'],'stopped')
        self.assertIsNotNone(child.poll())

    def test_exited_leader_does_not_leave_owned_group_child_running(self):
        body=('child=subprocess.Popen([sys.executable,"-c",'
              '"import signal,time; signal.signal(signal.SIGINT,signal.SIG_IGN); time.sleep(60)"])\n'
              '(root/"child_pid").write_text(str(child.pid))\n'
              'time.sleep(.1)\nos._exit(0)\n')
        child,record=self.fixture(body)
        (self.root/'release').touch()
        wait_until(lambda:(self.root/'child_pid').exists())
        child.wait(timeout=3)
        self.assertFalse(lifecycle.identity_matches(record,self.registry.token))
        self.assertTrue(lifecycle.owned_group_alive(record,self.registry.token))
        result=lifecycle.terminate_record(record,self.registry.token,.15,child)
        self.assertEqual(result['status'],'stopped')
        self.assertIn('SIGTERM',result['signals'])
        self.assertFalse(lifecycle.owned_group_alive(record,self.registry.token))

    def test_stale_identity_and_foreign_token_never_send_signal(self):
        child,record=self.fixture('time.sleep(60)\n')
        for changed in ({**record,'start_ticks':record['start_ticks']-1},
                        {**record,'run_token':'another_run'}):
            with patch.object(lifecycle.os,'killpg') as kill:
                result=lifecycle.terminate_record(changed,self.registry.token,.1)
                kill.assert_not_called()
                self.assertEqual(result['status'],'already_exited_or_identity_mismatch')
        self.assertIsNone(child.poll())

    def test_stop_marker_blocks_further_spawn_and_preserves_logs(self):
        child,record=self.fixture('time.sleep(60)\n')
        results=lifecycle.stop_registered(self.root,.1)
        child.wait(timeout=3)
        self.assertEqual(results[0]['status'],'stopped')
        self.assertTrue((self.root/'logs/fixture.log').is_file())
        self.assertTrue((self.root/'processes.json').is_file())
        with self.assertRaisesRegex(RuntimeError,'停止请求'):
            self.registry.spawn('never_created',['/bin/false'])
        self.assertFalse((self.root/'logs/never_created.log').exists())

    def test_short_successful_build_is_not_a_persistent_service(self):
        self.registry.run('short',[sys.executable,'-c','pass'],timeout_s=3)
        self.registry.ensure_alive()
        self.assertEqual(self.registry.children[0][0].returncode,0)

    def test_owned_detached_session_is_registered_and_stopped(self):
        body=('child=subprocess.Popen([sys.executable,"-c","import time; time.sleep(60)"],start_new_session=True)\n'
              '(root/"child_pid").write_text(str(child.pid))\ntime.sleep(60)\n')
        child,record=self.fixture(body)
        (self.root/'release').touch()
        wait_until(lambda:(self.root/'child_pid').exists())
        pid=int((self.root/'child_pid').read_text())
        self.registry.ensure_alive()
        self.assertTrue(any(item['pid']==pid for item in self.registry.data['processes']))
        results=lifecycle.stop_registered(self.root,.15)
        child.wait(timeout=3)
        self.assertTrue(any(item['pid']==pid and item['status']=='stopped' for item in results))
        self.assertTrue((self.root/'stop_scope.json').is_file())

    def test_video_child_exit_is_detected_even_when_gateway_lives(self):
        body=('child=subprocess.Popen([sys.executable,"-c","import time; time.sleep(60)","fixture.video"])\n'
              '(root/"child_pid").write_text(str(child.pid))\ntime.sleep(60)\n')
        child,record=self.fixture(body)
        (self.root/'release').touch()
        wait_until(lambda:(self.root/'child_pid').exists())
        self.registry.watch_child_module(child,'fixture.video',grace_s=.05)
        self.registry.ensure_alive()
        os.kill(int((self.root/'child_pid').read_text()),signal.SIGTERM)
        time.sleep(.08)
        self.assertIsNone(child.poll())
        with self.assertRaisesRegex(RuntimeError,'fixture.video'):
            self.registry.ensure_alive()

    def test_one_cleanup_error_does_not_skip_remaining_records(self):
        outputs=[]
        for number,name in enumerate(('first','second'),900000):
            output=(self.root/f'{name}.out').open('w');outputs.append(output)
            record={'name':name,'pid':number,'start_ticks':None}
            self.registry.children.append((None,output,record))
            self.registry.data['processes'].append(record)
        with patch.object(lifecycle,'terminate_record',side_effect=[RuntimeError('fixture failure'),{'status':'stopped'}]) as terminate:
            results=self.registry.close('failed')
        self.assertEqual(terminate.call_count,2)
        self.assertTrue(all(item.closed for item in outputs))
        self.assertEqual(results[0]['status'],'cleanup_failed')
        self.registry.children=[]
        self.registry.data['processes']=[]


class LauncherTests(unittest.TestCase):
    def test_missing_valued_abbreviated_or_repeated_flags_are_rejected_before_dispatch(self):
        invalid = ([], ['--simu'], ['--simulink', 'true'], ['--simulink', 'false'],
                   ['--simulink=true'], ['--simulink=false'],
                   ['--simulink='], ['--simulink', '--simulink'])
        with tempfile.TemporaryDirectory() as directory, \
             patch.object(stop, 'ROOT', Path(directory)), \
             patch.object(stop, 'stop_registered') as terminate, \
             patch.object(launcher, 'preflight') as preflight, \
             patch.object(launcher, 'execute') as execute:
            for entry in (launcher.main, stop.main):
                for argv in invalid:
                    with self.subTest(entry=entry.__module__, argv=argv), \
                         redirect_stderr(io.StringIO()):
                        try:
                            status = entry(argv)
                        except SystemExit as error:
                            status = error.code
                        self.assertEqual(status, 2)
            preflight.assert_not_called()
            execute.assert_not_called()
            terminate.assert_not_called()

    def test_interfaces_keep_component_contract_and_per_aircraft_gcs(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            args=launcher.argument_parser().parse_args(['--aircraft-model','rocket_jielian_a2416a','-n','2',
                                                        '--advertise-host','192.168.1.41'])
            launcher.write_interfaces(args,root,root/'assets')
            for ident in (1,2):
                config=configparser.ConfigParser();config.read(root/'ground_station'/f'aircraft_{ident}.ini')
                self.assertEqual(config['network']['host'],'192.168.1.41')
                self.assertEqual(config.getint('network','port'),8000+ident)
                self.assertEqual(config.getint('binary_forward','port'),8999+ident)
                self.assertIn(f':8554/jielian_a2416a_{ident}',config['video']['rtsp_url'])
            self.assertIn('control_tcp\taisheng_binary_udp\tjson_forward_udp\trtsp_url\tground_station_config',
                          (root/'interfaces.tsv').read_text().splitlines()[0])

        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            args=launcher.argument_parser().parse_args(['--aircraft-model','rocket_aisheng_d65','-n','2',
                                                        '--advertise-host','192.168.1.41'])
            launcher.write_interfaces(args,root,root/'assets')
            lines=(root/'interfaces.tsv').read_text().splitlines()
            self.assertEqual(lines[0],'aircraft_id\tmodel\tmavsdk_udp\tcontrol_tcp\taisheng_binary_udp\tjson_forward_udp\trtsp_url')
            for ident in (1,2):
                entry=json.loads((root/'ground_station'/f'command_{ident}.json').read_text())
                self.assertEqual(entry['rtsp_url'],f'rtsp://192.168.1.41:8554/aisheng_d65_{ident}')
                self.assertTrue(any('aisheng-d65/ground_station/main.py' in part for part in entry['command']))
                self.assertFalse(any('aisheng-d75' in part for part in entry['command']))
                self.assertIn(f'rocket_aisheng_d65_{ident}\t{14579+ident}\t{8000+ident}\t{8999+ident}\t{9099+ident}\t'
                              f'rtsp://192.168.1.41:8554/aisheng_d65_{ident}', lines[ident])

        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            args=launcher.argument_parser().parse_args(['--aircraft-model','rocket_hf_2603','-n','2',
                                                        '--advertise-host','192.168.1.41'])
            launcher.write_interfaces(args,root,root/'assets')
            lines=(root/'interfaces.tsv').read_text().splitlines()
            self.assertEqual(lines[0],'aircraft_id\tmodel\tmavsdk_udp\tcontrol_tcp\thf2603_binary_udp\tjson_forward_udp\trtsp_url')
            for ident in (1,2):
                entry=json.loads((root/'ground_station'/f'command_{ident}.json').read_text())
                self.assertEqual(entry['rtsp_url'],f'rtsp://192.168.1.41:8554/hf_2603_{ident}')
                self.assertTrue(any('hf-2603/ground_station/main.py' in part for part in entry['command']))
                self.assertIn(f'rocket_hf_2603_{ident}\t{14579+ident}\t{8000+ident}\t{8999+ident}\t{9099+ident}\t'
                              f'rtsp://192.168.1.41:8554/hf_2603_{ident}', lines[ident])

    def test_port_plan_uses_tcp_for_jielian_and_aisheng_control_ports(self):
        config=configparser.ConfigParser()
        config.read_dict({'network':{'px4_port_base':'14660','cj_port_base':'14680'}})
        expected={'rocket_two_axis_pod':('udp',8770),'rocket_aisheng_d75':('tcp',8001),
                  'rocket_aisheng_d65':('tcp',8001),'rocket_hf_2603':('tcp',8001),
                  'rocket_zhongke_d80':('udp',8880),'rocket_jielian_a2416a':('tcp',8001)}
        for model_name,(proto,base_port) in expected.items():
            args=launcher.argument_parser().parse_args(['--simulink','--aircraft-model',model_name,'-n','2'])
            ports=launcher.port_plan(config,args)
            self.assertIn((proto,base_port),ports)
            self.assertIn((proto,base_port+1),ports)
            self.assertEqual(ports.count(('tcp',8554)),1)
            self.assertNotIn(('tcp',8555),ports)
            self.assertNotIn(('tcp',8566),ports)
            other='udp' if proto=='tcp' else 'tcp'
            self.assertNotIn((other,base_port),ports)

    def test_configure_services_uses_release_build_type(self):
        source=(ROOT/'launcher.py').read_text(encoding='utf-8')
        match=re.search(r"registry\.run\('configure_services',\s*\[([^\]]+)\]\)",source)
        self.assertIsNotNone(match)
        self.assertIn("'-DCMAKE_BUILD_TYPE=Release'",match.group(1))

    def test_old_model_preflight_precedes_any_run_side_effect(self):
        config=configparser.ConfigParser()
        paths={'library':Path('/readonly/old.so')}
        args=launcher.argument_parser().parse_args(['--simulink'])
        with patch.object(launcher,'load_config',return_value=(config,paths)), \
             patch.object(model,'inspect_model',side_effect=ValueError('旧ABI')), \
             patch.object(launcher,'execute') as execute, \
             patch.object(launcher,'assert_workspace') as workspace, \
             patch.object(launcher,'existing_scene_processes') as conflicts, \
             patch.object(launcher.socket,'socket') as socket:
            self.assertEqual(launcher.main(['--simulink']),1)
            execute.assert_not_called();workspace.assert_not_called()
            conflicts.assert_not_called();socket.assert_not_called()

    def test_ensure_default_library_rebuilds_only_when_missing_or_stale(self):
        with tempfile.TemporaryDirectory() as directory:
            local=Path(directory);build=local/'build';lib=build/'libcj_plant.so'
            calls=[]
            def fake_run(cmd,capture_output=True,text=True):
                calls.append(cmd)
                if '--build' in cmd:
                    build.mkdir(parents=True,exist_ok=True)
                    lib.write_bytes(b'built-so-v1')
                return subprocess.CompletedProcess(cmd,0,'','')
            with patch.object(launcher,'LOCAL',local), \
                 patch.object(launcher,'plant_source_fingerprint',side_effect=['sha-v1','sha-v1','sha-v2']), \
                 patch.object(launcher.shutil,'which',return_value='/usr/bin/cmake'), \
                 patch.object(launcher.subprocess,'run',side_effect=fake_run):
                # 非默认路径绝不触发自动重建。
                self.assertFalse(launcher.ensure_default_library(Path('/readonly/custom.so')))
                self.assertEqual(calls,[])
                # 首次缺失自动构建并写指纹。
                self.assertTrue(launcher.ensure_default_library(lib))
                self.assertEqual(len(calls),2)
                # 源码与.so均未变时直接跳过。
                self.assertFalse(launcher.ensure_default_library(lib))
                self.assertEqual(len(calls),2)
                # 源码指纹变更时触发自动重建。
                self.assertTrue(launcher.ensure_default_library(lib))
                self.assertEqual(len(calls),4)

    def test_runtime_romfs_copy_routes_hil_and_keeps_sources_unchanged(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);source=root/'source';init=source/'init.d-posix'
            (init/'airframes').mkdir(parents=True)
            original=init/'px4-rc.simulator'
            original.write_text('#!/bin/sh\necho OLD_GZ_PATH\n')
            generated=root/'generated/px4';generated.mkdir(parents=True)
            airframe=generated/'4001_gz_rocket_two_axis_pod';airframe.write_text('param set SIM_GZ_EN 1\n')
            before=(original.read_bytes(),airframe.read_bytes())
            copied=launcher.copy_px4_etc(source,root/'runtime',generated.parent,'rocket_two_axis_pod',
                                          {'magnetic_enu_tesla':(1e-5,1e-5,-4e-5)})
            self.assertEqual(before,(original.read_bytes(),airframe.read_bytes()))
            text=copied.read_text()
            self.assertIn('param set PWM_MAIN_FUNC1 101',text)
            self.assertIn('param set CA_ROTOR1_PX -0.20849043443285356',text)
            self.assertIn('param set SIM_GZ_EN 0',text)
            self.assertIn('param set THR_MDL_FAC 0.45',text)
            self.assertIn('param set MPC_THR_HOVER 0.137',text)
            self.assertIn('param set MPC_THR_MIN 0.06',text)
            self.assertIn('param set MC_AIRMODE 1',text)
            self.assertIn('param set MC_ROLL_P 5.5',text)
            self.assertIn('param set MC_ROLLRATE_K 0.26',text)
            self.assertIn('param set MC_ROLLRATE_I 0.14',text)
            self.assertIn('param set MC_ROLLRATE_D 0.0023',text)
            self.assertIn('param set MC_YAWRATE_K 0.72',text)
            self.assertIn('param set MC_YAW_TQ_CUTOFF 6.0',text)
            self.assertIn('param set IMU_GYRO_CUTOFF 60',text)
            self.assertIn('param set IMU_DGYRO_CUTOFF 40',text)
            self.assertIn('param set EKF2_DECL_TYPE 0',text)
            self.assertIn('param set EKF2_MAG_DECL 45',text)
            # 从实际airframe构造效能矩阵，覆盖PX4在伪逆前清除弱控制轴的规则。
            params = {name: float(value) for name, value in
                      re.findall(r'^param set (CA_ROTOR\w+) ([^\s]+)$', text, re.MULTILINE)}
            allocator_source = (ROOT.parents[3]/'src/modules/control_allocator/ControlAllocator.cpp').read_text()
            match = re.search(r'fabsf\(matrix\(n, m\)\)\s*>\s*([0-9.]+)f', allocator_source)
            self.assertIsNotNone(match, 'PX4弱效能规则变化，须复核本接口回归')
            threshold = float(match.group(1))

            def effectiveness(ct_override=None):
                columns = []
                for i in range(int(params['CA_ROTOR_COUNT'])):
                    prefix = f'CA_ROTOR{i}_'
                    position = np.array([params[prefix+axis] for axis in ('PX','PY','PZ')])
                    axis = np.array([params[prefix+key] for key in ('AX','AY','AZ')])
                    axis /= np.linalg.norm(axis)
                    ct = params[prefix+'CT'] if ct_override is None else ct_override
                    km = params[prefix+'KM']
                    columns.append(np.r_[ct*np.cross(position, axis)-ct*km*axis, ct*axis])
                matrix = np.column_stack(columns)
                matrix[np.all(np.abs(matrix) <= threshold, axis=1)] = 0.
                return matrix

            matrix = effectiveness()
            self.assertTrue(np.any(np.abs(matrix[2]) > threshold), '偏航效能被PX4当作弱控制轴清零')
            self.assertEqual(np.linalg.matrix_rank(matrix), 4)
            mix = np.linalg.pinv(matrix)
            yaw_scale = np.max(mix[:, 2])
            self.assertGreater(yaw_scale, 0.)
            mix[:, 2] /= yaw_scale
            mix[:, 5] /= np.mean(np.abs(mix[:, 5]))
            commands = []
            for yaw in (.01, -.01):
                control = np.array([0., 0., yaw, 0., 0., -.137])
                motors = mix @ control
                self.assertTrue(np.all((motors > 0.) & (motors < 1.)))
                allocated_yaw = (matrix @ motors)[2] * yaw_scale
                self.assertAlmostEqual(allocated_yaw, yaw, places=7)
                commands.append(motors)
            difference = commands[0]-commands[1]
            np.testing.assert_array_equal(np.sign(difference), [1., 1., -1., -1.])
            # 原CT=1缺陷必须能被此规则实际识别，不能仅检查一条配置字符串。
            broken = effectiveness(ct_override=1.)
            self.assertEqual(np.linalg.matrix_rank(broken), 3)
            self.assertTrue(np.all(broken[2] == 0.))
            # 真正由sh解释优先分支；param和simulator模块均为本测试内函数桩。
            command=('param(){ :; }; simulator_mavlink(){ echo HIL "$@"; }; '
                     'PX4_SIMULATOR=simulink; PX4_CJ_UDP_PORT=14660; '
                     f'. "{root}/runtime/init.d-posix/px4-rc.simulator"')
            result=subprocess.run(['/bin/sh','-c',command],env={**os.environ,'PATH':str(root/'runtime/init.d-posix')+':'+os.environ['PATH']},capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertIn('HIL start -u 14660',result.stdout)
            self.assertNotIn('OLD_GZ_PATH',result.stdout)

    def test_stop_without_registration_never_searches_or_signals_processes(self):
        with tempfile.TemporaryDirectory() as directory,patch.object(stop,'ROOT',Path(directory)), \
             patch.object(stop,'stop_registered') as terminate:
            self.assertEqual(stop.main(['--simulink']),1)
            terminate.assert_not_called()

    def test_existing_scene_processes_allows_foreign_slot_b_and_blocks_conflicts(self):
        def seed(proc_root, pid, argv, env=None, state='S'):
            pdir = proc_root / str(pid)
            pdir.mkdir(parents=True, exist_ok=True)
            (pdir / 'cmdline').write_bytes(b'\0'.join(item.encode() for item in argv) + b'\0')
            env_bytes = b'\0'.join(f'{k}={v}'.encode() for k, v in (env or {}).items())
            (pdir / 'environ').write_bytes(env_bytes + (b'\0' if env_bytes else b''))
            (pdir / 'stat').write_text(f'{pid} (fake) {state} 1 {pid} {pid} 0 -1 0 0 0 0 0 0 0 0 20 0 1 0 100\n')

        with tempfile.TemporaryDirectory() as directory:
            proc_root = Path(directory) / 'proc'
            proc_root.mkdir()
            slot_b_env = {'GZ_PARTITION': 'px4_slot_b_8b4d'}
            seed(proc_root, 1001, ['/home/aeroarx/lyh/px4-sim-41/PX4-Autopilot/build/px4_sitl_default/bin/px4',
                                   '-d', '/tmp/px4-sim-manager/run_b/etc', '-i', '10', '-w', '/tmp/px4-sim-manager/run_b/rootfs_1'], slot_b_env)
            seed(proc_root, 1002, ['gz', 'sim', '-r', '-s', '/tmp/px4-sim-manager/run_b/world.sdf'], slot_b_env)
            seed(proc_root, 1003, ['python3', '/home/aeroarx/lyh/px4-sim-41/px4-gazebo-assets/models/gimbals/two_axis_pod/controller/service/gimbal_bridge.py'], slot_b_env)
            seed(proc_root, 1004, ['python3', '/home/aeroarx/lyh/px4-sim-41/px4-gazebo-assets/models/gimbals/two_axis_pod/controller/service/rtsp_relay.py', '--port', '9555'], slot_b_env)
            seed(proc_root, 1005, ['python3', '/home/aeroarx/lyh/px4-sim-41/PX4-Autopilot/scenarios/02_rocket_two_axis_pod/target_manager.py'], slot_b_env)
            seed(proc_root, 1006, ['python3', '/home/aeroarx/lyh/px4-sim-41/PX4-Autopilot/scenarios/02_rocket_two_axis_pod/collision_manager.py'], slot_b_env)
            # 槽位 B 完整实例（instance=10，独立 partition）不应阻塞 CJ 启动。
            self.assertEqual(launcher.existing_scene_processes(count=2, proc_root=proc_root), [])

            # 僵尸进程也不应误报冲突。
            seed(proc_root, 1007, ['/tmp/build/px4_sitl_default/bin/px4', '-i', '0'],
                 {'GZ_PARTITION': launcher.DEFAULT_SCENE_PARTITION}, state='Z')
            self.assertEqual(launcher.existing_scene_processes(count=2, proc_root=proc_root), [])

            # 冲突 1：默认场景 02 分区（覆盖 Gazebo Harmonic 改写为单字符串 argv[0] 的真实格式）。
            seed(proc_root, 2001, ['gz sim -r -s --headless-rendering /tmp/px4-scenarios/02_rocket_two_axis_pod/world.sdf'],
                 {'GZ_PARTITION': launcher.DEFAULT_SCENE_PARTITION})
            found = launcher.existing_scene_processes(count=2, proc_root=proc_root)
            self.assertEqual([item['pid'] for item in found], [2001])
            self.assertIn('default_scene', found[0]['reasons'])

            # 冲突 2：活跃 CJ 运行。
            seed(proc_root, 2002, ['gz', 'sim', '-r', '-s', '/tmp/cj/world.sdf'],
                 {'GZ_PARTITION': 'cj_runtime_deadbeef', 'CJ_RUN_TOKEN': 'deadbeef'})
            found = launcher.existing_scene_processes(count=2, proc_root=proc_root)
            self.assertIn('cj_runtime', next(i['reasons'] for i in found if i['pid'] == 2002))

            # 冲突 3：外部槽位 A PX4 占用 instance 0。
            seed(proc_root, 2003, ['/home/aeroarx/lyh/px4-sim-41/PX4-Autopilot/build/px4_sitl_default/bin/px4', '-i', '0'],
                 {'GZ_PARTITION': 'px4_slot_a_1234'})
            found = launcher.existing_scene_processes(count=2, proc_root=proc_root)
            self.assertIn('px4_instance_0', next(i['reasons'] for i in found if i['pid'] == 2003))

            # 冲突 4：未隔离分区的裸 gz sim。
            seed(proc_root, 2004, ['gz', 'sim', '-r', '-s', '/tmp/other/world.sdf'], {})
            found = launcher.existing_scene_processes(count=2, proc_root=proc_root)
            self.assertIn('unisolated_partition', next(i['reasons'] for i in found if i['pid'] == 2004))

    def test_check_px4_instance_locks_rejects_only_overlapping_instances(self):
        with tempfile.TemporaryDirectory() as directory:
            lock_dir = Path(directory)
            holder_code = (
                'import fcntl, sys, time\n'
                'f = open(sys.argv[1], "w+")\n'
                'fcntl.lockf(f, fcntl.LOCK_EX | fcntl.LOCK_NB)\n'
                'open(sys.argv[2], "w").close()\n'
                'time.sleep(30)\n'
            )
            # 仅锁住槽位 B 的 instance 10，instance 0..1 应放行。
            ready_b = lock_dir / 'ready_b'
            proc_b = subprocess.Popen([sys.executable, '-c', holder_code, str(lock_dir / 'px4_lock-10'), str(ready_b)])
            try:
                wait_until(ready_b.exists)
                launcher.check_px4_instance_locks(2, lock_dir=lock_dir)
                # 锁住 instance 1，count=1 放行、count=2 拒绝。
                ready_1 = lock_dir / 'ready_1'
                proc_1 = subprocess.Popen([sys.executable, '-c', holder_code, str(lock_dir / 'px4_lock-1'), str(ready_1)])
                try:
                    wait_until(ready_1.exists)
                    launcher.check_px4_instance_locks(1, lock_dir=lock_dir)
                    with self.assertRaisesRegex(RuntimeError, 'px4_lock-1'):
                        launcher.check_px4_instance_locks(2, lock_dir=lock_dir)
                finally:
                    proc_1.terminate(); proc_1.wait(timeout=3)
            finally:
                proc_b.terminate(); proc_b.wait(timeout=3)


    def test_aircraft_ids_selection_ports_locks_and_instance_config(self):
        self.assertEqual(launcher.resolve_aircraft_ids(None, None), (1,))
        self.assertEqual(launcher.resolve_aircraft_ids(2, None), (1, 2))
        self.assertEqual(launcher.resolve_aircraft_ids(None, '2'), (2,))
        self.assertEqual(launcher.resolve_aircraft_ids(None, '4,2'), (2, 4))
        for count, raw in ((2, '2'), (None, ''), (None, '0'), (None, '11'), (None, '2,2'), (None, '2,')):
            with self.subTest(count=count, raw=raw), self.assertRaises(ValueError):
                launcher.resolve_aircraft_ids(count, raw)

        config = configparser.ConfigParser(interpolation=None)
        config.read(ROOT / 'config.ini', encoding='utf-8')
        args = launcher.argument_parser().parse_args(['--simulink', '--aircraft-model', 'rocket_jielian_a2416a', '--aircraft-ids', '2'])
        args.aircraft_ids = launcher.resolve_aircraft_ids(args.count, args.aircraft_ids)
        args.count = len(args.aircraft_ids)
        ports = set(launcher.port_plan(config, args))
        self.assertIn(('udp', 14581), ports)
        self.assertIn(('udp', 14281), ports)
        self.assertIn(('tcp', 8002), ports)
        self.assertIn(('udp', 9001), ports)
        self.assertIn(('udp', 7002), ports)
        self.assertIn(('tcp', 8554), ports)
        self.assertNotIn(('udp', 14580), ports)
        self.assertNotIn(('tcp', 8001), ports)

        with tempfile.TemporaryDirectory() as tmp:
            run = Path(tmp)
            (run / 'logs').mkdir()
            gen_dir = run / 'gen2'
            gen_dir.mkdir()
            (gen_dir / 'parameters.json').write_text(json.dumps({'simulation': {'spawn_pose': '0 0 0.2 0 0 0'}}), encoding='utf-8')
            metadata = {'models': [{
                'model': 'rocket_jielian_a2416a_2',
                'generated_model_dir': str(gen_dir),
                'cg_model_flu_m': [0.0, 0.0, 0.0],
                'imu': {'position_base_flu': [0.0, 0.0, 0.0]},
                'gps': {'position_base_flu': [0.0, 0.0, 0.0]},
            }]}
            out_ini = run / 'instance_2.ini'
            launcher.write_instance_config(
                out_ini, config, {'library': run / 'lib.so'}, metadata, 0, [run / 's2.sock'], run, aircraft_id=2
            )
            parsed = configparser.ConfigParser(interpolation=None)
            parsed.read(out_ini, encoding='utf-8')
            self.assertEqual(parsed['instance']['index'], '1')
            self.assertEqual(parsed['instance']['model_name'], 'rocket_jielian_a2416a_2')
            self.assertEqual(parsed['instance']['px4_port'], str(config.getint('network', 'px4_port_base') + 1))
            self.assertEqual(parsed['instance']['udp_port'], str(config.getint('network', 'cj_port_base') + 1))
            self.assertTrue(parsed['instance']['log'].endswith('cj_2.jsonl'))

            # 外部进程持有 px4_lock-0 不应阻塞仅启动 instance=1（2 号机），但会阻塞 instance=0
            lock_dir = run / 'locks'
            lock_dir.mkdir()
            ready0 = lock_dir / 'ready0'
            holder_code = (
                'import fcntl, sys, time; f=open(sys.argv[1],"w+"); '
                'fcntl.lockf(f, fcntl.LOCK_EX|fcntl.LOCK_NB); '
                'open(sys.argv[2],"w").close(); time.sleep(30)'
            )
            proc0 = subprocess.Popen([sys.executable, '-c', holder_code, str(lock_dir / 'px4_lock-0'), str(ready0)])
            try:
                wait_until(ready0.exists)
                launcher.check_px4_instance_locks(lock_dir=lock_dir, instances=(1,))
                with self.assertRaisesRegex(RuntimeError, 'px4_lock-0'):
                    launcher.check_px4_instance_locks(lock_dir=lock_dir, instances=(0, 1))
            finally:
                proc0.terminate(); proc0.wait(timeout=3)

if __name__=='__main__': unittest.main()
