"""正式 CJ 专属启动器；旧模型在运行目录、构建或进程副作用前被拒绝。"""
from __future__ import annotations
import argparse
import configparser
import csv
from datetime import datetime, timezone
import fcntl
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess
import sys
import time
import uuid

ROOT = Path(__file__).resolve().parent
PX4_ROOT = ROOT.parents[3]
SCENE = PX4_ROOT / 'scenarios/02_rocket_two_axis_pod'
LOCAL = ROOT / '_local'
WORLD = 'geo_32_217857_119_105878'
MODELS = {
 'rocket_two_axis_pod': ('two_axis_pod','controller','gz-two-axis-pod-controller','dyt_udp_bridge',8770),
 'rocket_aisheng_d75': ('aisheng-d75','controller','gz-aisheng-d75-controller','aisheng_udp_bridge',8001),
 'rocket_aisheng_d65': ('aisheng-d65','controller','gz-aisheng-d65-controller','aisheng_udp_bridge',8001),
 'rocket_zhongke_d80': ('zhongke-d80','controller','gz-zhongke-d80-controller','zhongke_udp_bridge',8880),
 'rocket_jielian_a2416a': ('jielian-A2416A','','gz-jielian-a2416a-controller','aisheng_udp_bridge',8001),
 'rocket_hf_2603': ('hf-2603','controller','gz-hf-2603-controller','hf2603_udp_bridge',8001),
}
TCP_CONTROL_MODELS = {'rocket_aisheng_d75', 'rocket_aisheng_d65', 'rocket_jielian_a2416a', 'rocket_hf_2603'}
sys.path.insert(0, str(ROOT.parent))
from check_workspace import assert_workspace
try:
    from .lifecycle import Registry, write_json
except ImportError:
    from lifecycle import Registry, write_json


def digest(path):
    with Path(path).open('rb') as source:
        return hashlib.file_digest(source, 'sha256').hexdigest()


def argument_parser():
    p = argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    p.add_argument('--simulink',action='store_true',help='启用CJ动力学，无需指定值')
    p.add_argument('--config',type=Path,default=Path(os.environ.get('CJ_RUNTIME_CONFIG',ROOT/'config.ini')))
    p.add_argument('-n','--count',type=int,choices=range(1,11),default=None)
    p.add_argument('--aircraft-ids',default=None,help='指定启动的飞机编号列表（逗号分隔，1～10，如 2 或 2,4；与 -n/--count 互斥）')
    for flag in ('gui','offline','enable-collision'): p.add_argument('--'+flag,action='store_true')
    p.add_argument('--advertise-host',default='')
    p.add_argument('--encoder',choices=['nvenc'],default='nvenc')
    p.add_argument('--tracking-backend',choices=['sim_truth','csrt'],default='sim_truth')
    p.add_argument('--aircraft-model',choices=MODELS,default='rocket_two_axis_pod')
    p.add_argument('--mount-pitch-deg',type=float,default=None)
    p.add_argument('--flight-vibration',choices=['off','afly5'],default='off')
    p.add_argument('--wind-speed',type=float,default=0.)
    p.add_argument('--wind-direction',type=float,default=0.)
    p.add_argument('--target-qgc-address',default='127.0.0.1:14550')
    p.add_argument('--target-sysid',type=int,default=200)
    return p


def resolve_aircraft_ids(count, raw_aircraft_ids=None):
    if isinstance(raw_aircraft_ids, (tuple, list)):
        ids = tuple(sorted(int(item) for item in raw_aircraft_ids))
        if not ids or len(set(ids)) != len(ids) or any(not 1 <= item <= 10 for item in ids):
            raise ValueError(f'--aircraft-ids 无效：{raw_aircraft_ids}')
        return ids
    if count is not None and raw_aircraft_ids is not None:
        raise ValueError('-n/--count 与 --aircraft-ids 不能同时指定')
    if raw_aircraft_ids is not None:
        raw = str(raw_aircraft_ids)
        if not raw or raw.startswith(',') or raw.endswith(',') or ',,' in raw or any(ch.isspace() for ch in raw):
            raise ValueError(f'--aircraft-ids 格式无效：{raw}（示例：2 或 2,4）')
        seen = set()
        for token in raw.split(','):
            if not re.fullmatch(r'(10|[1-9])', token):
                raise ValueError(f'--aircraft-ids 中的飞机编号必须是 1～10 的整数：{token}')
            value = int(token)
            if value in seen:
                raise ValueError(f'--aircraft-ids 包含重复的飞机编号：{value}')
            seen.add(value)
        return tuple(sorted(seen))
    resolved_count = 1 if count is None else int(count)
    if not 1 <= resolved_count <= 10:
        raise ValueError('架数必须是 1～10 的整数')
    return tuple(range(1, resolved_count + 1))


def selected_aircraft_ids(args):
    raw = getattr(args, 'aircraft_ids', None)
    if isinstance(raw, (tuple, list)) and raw:
        return tuple(raw)
    return resolve_aircraft_ids(getattr(args, 'count', None), raw)


def load_config(path):
    config=configparser.ConfigParser(interpolation=None)
    if not config.read(path,encoding='utf-8'):
        raise ValueError(f'正式链路尚未就绪：缺少CJ配置 {path}')
    paths={}
    for key in ('library','backend','driver','px4_bin','px4_etc','assets_root'):
        value=Path(config.get('paths',key)).expanduser()
        paths[key]=(value if value.is_absolute() else PX4_ROOT/value).resolve()
    if os.environ.get('PX4_GAZEBO_ASSETS_ROOT'):
        paths['assets_root']=Path(os.environ['PX4_GAZEBO_ASSETS_ROOT']).resolve()
    run_root=Path(config.get('runtime','root'))
    paths['run_root']=(run_root if run_root.is_absolute() else PX4_ROOT/run_root).resolve()
    if not paths['run_root'].is_relative_to(LOCAL.resolve()):
        raise ValueError('CJ运行目录必须位于runtime/_local，禁止复用旧场景/tmp目录')
    step=config.getfloat('simulation','step_s')
    if not math.isfinite(step) or step not in (.001,.004): raise ValueError('正式物理步只支持1ms或4ms')
    config.getboolean('simulation','parallel_requests',fallback=True)
    for key in ('startup_timeout_s','shutdown_timeout_s'):
        value=config.getfloat('runtime',key)
        if not math.isfinite(value) or value<=0: raise ValueError(key+'必须为有限正数')
    if config.getint('model','required_abi')!=2: raise ValueError('正式运行只接受统一环境ABI2')
    return config,paths


DEFAULT_SCENE_PARTITION = 'px4_scenario_02_rocket_two_axis_pod'


def _px4_instance_from_argv(argv):
    for idx in range(1, len(argv)):
        arg = argv[idx]
        if arg in ('-i', '--instance'):
            if idx + 1 < len(argv) and argv[idx + 1].isdigit():
                return int(argv[idx + 1])
            return None
        if arg.startswith('-i') and arg[2:].isdigit():
            return int(arg[2:])
        if arg.startswith('--instance=') and arg[11:].isdigit():
            return int(arg[11:])
    return 0


def _proc_is_zombie(proc):
    try:
        fields = (proc / 'stat').read_text(encoding='utf-8', errors='replace').rsplit(')', 1)[1].split()
        return bool(fields) and fields[0] == 'Z'
    except (OSError, IndexError):
        return False


def _proc_env_fields(proc):
    fields = {'GZ_PARTITION': '', 'CJ_RUN_TOKEN': '', 'GIMBAL_RUNDIR': ''}
    try:
        raw = (proc / 'environ').read_bytes().split(b'\0')
    except OSError:
        return fields
    for item in raw:
        if b'=' not in item:
            continue
        key, value = item.split(b'=', 1)
        name = key.decode('utf-8', errors='replace')
        if name in fields:
            fields[name] = value.decode('utf-8', errors='replace')
    return fields


def existing_scene_processes(count=1, proc_root=None, *, instances=None):
    """只读冲突检查；放行不同槽位的独立分区实例，发现本场景/同实例段冲突时拒绝启动且绝不停止对方。"""
    root = Path(os.environ.get('SCENARIO02_PROC_ROOT', '/proc')) if proc_root is None else Path(proc_root)
    if not root.is_dir():
        return []
    default_dirs = {'/tmp/px4-scenarios/02_rocket_two_axis_pod'}
    tmpdir = os.environ.get('TMPDIR')
    if tmpdir:
        default_dirs.add(str(Path(tmpdir) / 'px4-scenarios/02_rocket_two_axis_pod'))
    services = {'gimbal_bridge.py', 'target_manager.py', 'radar_manager.py', 'collision_manager.py'}
    payload_markers = (
        'two_axis_pod/controller/service/rtsp_relay.py',
        'zhongke-d80/controller/service/rtsp_relay.py',
        'aisheng-d75/gateway/',
        'aisheng-d65/gateway/',
        'hf-2603/gateway/',
        'jielian-A2416A/',
        'gateway.video_worker',
    )
    found = []
    for proc in root.iterdir():
        if not proc.name.isdigit() or int(proc.name) == os.getpid():
            continue
        if _proc_is_zombie(proc):
            continue
        try:
            argv = [item.decode(errors='replace') for item in (proc / 'cmdline').read_bytes().split(b'\0') if item]
        except OSError:
            continue
        if not argv:
            continue
        executable = Path(argv[0]).name
        joined = ' '.join(argv)
        is_px4 = any('/build/px4_sitl' in item and '/bin/px4' in item for item in argv[:2])
        is_gz_sim = (
            any(Path(item).name == 'gz' and argv[i + 1] == 'sim' for i, item in enumerate(argv[:-1])) or
            bool(re.search(r'(^|[ /])gz\s+sim(\s|$)', joined))
        )
        is_service = (
            ((executable.startswith('python') or executable in services) and
             any(Path(item).name in services for item in argv[:4])) or
            any(marker in joined for marker in payload_markers)
        )
        if not (is_px4 or is_gz_sim or is_service):
            continue
        env = _proc_env_fields(proc)
        partition = env['GZ_PARTITION']
        cj_token = env['CJ_RUN_TOKEN']
        gimbal_rundir = env['GIMBAL_RUNDIR']
        in_default_dir = any(path in joined or gimbal_rundir.startswith(path + '/') for path in default_dirs)
        reasons = []
        if partition == DEFAULT_SCENE_PARTITION or in_default_dir:
            reasons.append('default_scene')
        if partition.startswith('cj_runtime_') or cj_token:
            reasons.append('cj_runtime')
        target_instances = set(range(count)) if instances is None else set(instances)
        if is_px4:
            instance = _px4_instance_from_argv(argv)
            if instance is not None and instance in target_instances:
                reasons.append(f'px4_instance_{instance}')
        if not partition and not cj_token:
            reasons.append('unisolated_partition')
        if reasons:
            found.append({'pid': int(proc.name), 'command': argv, 'partition': partition, 'reasons': reasons})
    return found


def check_px4_instance_locks(count=1, lock_dir=None, *, instances=None):
    root = Path(os.environ.get('SCENARIO02_PX4_LOCK_DIR', '/tmp')) if lock_dir is None else Path(lock_dir)
    target_instances = range(count) if instances is None else instances
    for instance in target_instances:
        lock = root / f'px4_lock-{instance}'
        if lock.exists():
            with lock.open('r+') as handle:
                try:
                    fcntl.lockf(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError as error:
                    raise RuntimeError(
                        f'PX4 实例锁 {lock} 已被占用（instance={instance}），拒绝冲突启动；未停止任何进程'
                    ) from error
                finally:
                    fcntl.lockf(handle, fcntl.LOCK_UN)


def port_plan(config,args):
    aircraft_ids=selected_aircraft_ids(args)
    base={key:config.getint('network',key+'_port_base') for key in ('px4','cj')}
    ports=[]
    for pos,ident in enumerate(aircraft_ids):
        i=ident-1
        ports.extend([('udp',base['px4']+i),('udp',base['cj']+i),('udp',9000+i),
                      ('udp',14580+i),('udp',18570+i),('udp',14280+i),('udp',13030+i)])
        ports.append(('tcp' if args.aircraft_model in TCP_CONTROL_MODELS else 'udp',MODELS[args.aircraft_model][4]+i))
        if pos==0: ports.append(('tcp',8554))
        if args.aircraft_model in TCP_CONTROL_MODELS:
            ports.append(('udp',7001+i))
    if any(not 1<=port<=65535 for _,port in ports) or len(set(ports))!=len(ports):
        raise ValueError('CJ端口范围无效或与既有接口冲突')
    return ports


def plant_source_fingerprint():
    generated=ROOT.parent/'model_source/generated/linux_ert/code/CJ_Gazebo_Plant_ert_rtw'
    if not (generated/'CJ_Gazebo_Plant.h').is_file():
        raise ValueError('缺少CJ统一环境生成代码，请先在MATLAB执行统一导出')
    sources=[ROOT/'CMakeLists.txt',ROOT/'cj_model_api.c',ROOT/'cj_model_api.h']
    for path in sorted(generated.iterdir()):
        if path.is_file() and path.suffix in ('.c','.h') and path.name not in ('ert_main.c','rt_main.c'):
            sources.append(path)
    hasher=hashlib.sha256()
    for path in sources:
        hasher.update(str(path.relative_to(PX4_ROOT)).encode('utf-8'))
        hasher.update(b'\0')
        hasher.update(digest(path).encode('ascii'))
        hasher.update(b'\n')
    return hasher.hexdigest()


def ensure_default_library(library):
    """默认构建路径在.so缺失或生成C源码变更时自动重建；自定义路径绝不触碰。"""
    build_dir=LOCAL/'build'
    default_library=(build_dir/'libcj_plant.so').resolve()
    if library.resolve()!=default_library:
        return False
    source_sha=plant_source_fingerprint()
    stamp=build_dir/'.cj_plant_sources.sha256'
    if library.is_file() and stamp.is_file():
        try:
            recorded=json.loads(stamp.read_text(encoding='utf-8'))
            if recorded.get('sources_sha256')==source_sha and recorded.get('library_sha256')==digest(library):
                return False
        except (OSError,ValueError,TypeError):
            pass
    if shutil.which('cmake') is None:
        raise ValueError('缺少自动构建CJ模型所需的cmake命令')
    print('检测到CJ模型源码更新或动态库缺失，正在自动重建 libcj_plant.so ...',flush=True)
    for command in (['cmake','-S',str(ROOT),'-B',str(build_dir),'-DCMAKE_BUILD_TYPE=Release'],
                    ['cmake','--build',str(build_dir),'-j2']):
        completed=subprocess.run(command,capture_output=True,text=True)
        if completed.returncode!=0:
            detail=(completed.stderr or completed.stdout or '').strip()
            raise RuntimeError(f'自动重建 libcj_plant.so 失败：{detail}')
    if not library.is_file():
        raise RuntimeError(f'自动重建完成后仍缺少目标动态库：{library}')
    write_json(stamp,{'sources_sha256':source_sha,'library_sha256':digest(library)})
    return True


def preflight(args):
    config,paths=load_config(args.config)
    try:
        ensure_default_library(paths['library'])
    except (OSError,ValueError,RuntimeError) as error:
        raise ValueError(f'正式链路尚未就绪：CJ统一环境模型自动构建失败：{error}') from error
    try:
        from .model import inspect_model
    except ImportError:
        from model import inspect_model
    # 此处只查询ABI元数据，不initialize；先于端口绑定、mkdir和任何业务构建。
    try: model=inspect_model(paths['library'])
    except (OSError,ValueError,AttributeError) as error:
        raise ValueError(f'正式链路尚未就绪：CJ统一环境模型预检失败：{error}') from error
    workspace=assert_workspace(px4_root=PX4_ROOT,assets_root=paths['assets_root'])
    if args.flight_vibration!='off': raise ValueError('CJ模式尚未适配afly5，请使用off')
    if args.aircraft_model in ('rocket_zhongke_d80','rocket_jielian_a2416a') and args.tracking_backend!='sim_truth':
        raise ValueError('该组合只支持sim_truth')
    if args.mount_pitch_deg is not None:
        if args.aircraft_model!='rocket_jielian_a2416a': raise ValueError('--mount-pitch-deg仅支持rocket_jielian_a2416a')
        if not math.isfinite(args.mount_pitch_deg) or not 0<=args.mount_pitch_deg<=90: raise ValueError('--mount-pitch-deg必须位于[0,90]')
    if (not math.isfinite(args.wind_speed) or not 0<=args.wind_speed<=100 or
        not math.isfinite(args.wind_direction) or not 0<=args.wind_direction<360): raise ValueError('风速/方向无效')
    aircraft_ids=selected_aircraft_ids(args)
    args.aircraft_ids=aircraft_ids
    args.count=len(aircraft_ids)
    instances=[ident-1 for ident in aircraft_ids]
    if not 1<=args.target_sysid<=251 or any(args.target_sysid<=ident<=args.target_sysid+3 for ident in aircraft_ids):
        raise ValueError('靶机SYSID范围无效或冲突')
    conflicts=existing_scene_processes(instances=instances)
    if conflicts: raise RuntimeError('已有冲突的PX4/Gazebo或本场景业务服务运行，拒绝冲突启动；未停止任何进程：'+json.dumps(conflicts,ensure_ascii=False))
    check_px4_instance_locks(instances=instances)
    if not paths['px4_bin'].is_file() or not paths['px4_etc'].is_dir():
        raise ValueError('请先独立构建PX4 SITL；CJ入口不修改共享构建或ROMFS')
    bridge=paths['px4_bin'].parent/('px4-'+MODELS[args.aircraft_model][3])
    if not bridge.is_file() or not os.access(bridge,os.X_OK):
        raise ValueError('缺少选定组合的PX4载荷业务模块：'+str(bridge))
    if any(char.isspace() for char in args.advertise_host): raise ValueError('advertise-host不能含空白')
    for command in ('gz','cmake'):
        if shutil.which(command) is None: raise ValueError('缺少true所需命令：'+command)
    probes=[]
    try:
        for protocol,port in port_plan(config,args):
            item=socket.socket(socket.AF_INET,socket.SOCK_DGRAM if protocol=='udp' else socket.SOCK_STREAM)
            probes.append(item)
            if protocol=='tcp': item.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
            item.bind(('0.0.0.0',port))
    finally:
        for item in probes: item.close()
    return config,paths,model,workspace


def copy_px4_etc(source,destination,generated_model,model_name,world_meta=None):
    """仅修改runtime副本；CA编号与CJ已标定的1/3/4/2物理顺序一致。"""
    shutil.copytree(source,destination)
    init=destination/'init.d-posix'
    original=init/'px4-rc.simulator'
    original.write_text('#!/bin/sh\n# CJ本次运行优先分支。\nif [ "${PX4_SIMULATOR}" = "simulink" ]; then\n'
                        '    . px4-rc.simulink\n    return $?\nfi\n'+original.read_text())
    shutil.copyfile(ROOT/'px4-rc.simulink',init/'px4-rc.simulink')
    candidates=list((generated_model/'px4').glob(f'*_gz_{model_name}'))
    if len(candidates)!=1: raise ValueError('生成机体文件必须唯一')
    for old in (init/'airframes').glob(f'*_gz_{model_name}'): old.unlink()
    output=init/'airframes'/candidates[0].name
    output.write_bytes(candidates[0].read_bytes())
    # 沿用CJ物理参数而不是把资产对称几何或惯量倒灌模型。
    positions=((.2087025664672095,.208151023177884,.09095),
               (-.20849043443285356,-.20904197772217906,.09095),
               (.2087025664672095,-.20904197772217906,.09095),
               (-.20849043443285356,.208151023177884,.09095))
    with output.open('a',encoding='utf-8') as stream:
        stream.write('\n# CJ本次HIL运行；不启动gz飞控桥。\nparam set SIM_GZ_EN 0\nparam set EKF2_HGT_REF 1\nparam set CA_ROTOR_COUNT 4\n')
        # HIL传递实际电机signal。采用KV380+1313推力线性化系数THR_MDL_FAC=0.45（悬停至高油门斜率比0.99x）。
        # MPC_THR_HOVER=0.137由5kg/海平面/J=0物理悬停油门0.2121经t=0.45*s^2+0.55*s精确映射得到；
        # MPC_THR_MIN=0.06对应物理油门s=0.1008（高于死区0.0404，静推重比0.392，保留约61%下降裕度）；
        # 基于05_51_39.ulg失稳复现与libcj_plant.so阶跃/频域辨识（CJ+HIL环路延时约48ms，高于真机约24ms）：
        # 1) Roll/Pitch角速率环收敛至K=0.26, P=0.15, I=0.14, D=0.0023，Yaw收敛至K=0.72, P=0.20, I=0.11；
        # 2) 无振动仿真放宽IMU/Yaw滤波至60/40/35/6.0Hz消除冗余相位滞后（全油门段RP PM≈57°/GM≈7.2dB，Yaw PM≈45°）；
        # 3) 开启MC_AIRMODE=1防止低油门大角速率（body_rate Offboard）时双电机及以上零点削底失控；
        # 4) 姿态外环MC_ROLL_P/MC_PITCH_P=5.5与内环带宽保持约1:3频带分离。
        stream.write(
            'param set THR_MDL_FAC 0.45\n'
            'param set MPC_THR_HOVER 0.137\n'
            'param set MPC_THR_MIN 0.06\n'
            'param set MPC_THR_MAX 1\n'
            'param set MPC_USE_HTE 0\n'
            'param set MC_ROLL_P 5.5\n'
            'param set MC_PITCH_P 5.5\n'
            'param set MC_YAW_P 2.8\n'
            'param set MC_ROLLRATE_K 0.26\n'
            'param set MC_ROLLRATE_P 0.15\n'
            'param set MC_ROLLRATE_I 0.14\n'
            'param set MC_ROLLRATE_D 0.0023\n'
            'param set MC_RR_INT_LIM 0.3\n'
            'param set MC_ROLLRATE_MAX 150\n'
            'param set MC_PITCHRATE_K 0.26\n'
            'param set MC_PITCHRATE_P 0.15\n'
            'param set MC_PITCHRATE_I 0.14\n'
            'param set MC_PITCHRATE_D 0.0023\n'
            'param set MC_PR_INT_LIM 0.3\n'
            'param set MC_PITCHRATE_MAX 150\n'
            'param set MC_YAWRATE_K 0.72\n'
            'param set MC_YAWRATE_P 0.2\n'
            'param set MC_YAWRATE_I 0.11\n'
            'param set MC_YAWRATE_D 0\n'
            'param set MC_YR_INT_LIM 0.3\n'
            'param set MC_YAWRATE_MAX 100\n'
            'param set MC_YAW_TQ_CUTOFF 6.0\n'
            'param set MC_AIRMODE 1\n'
            'param set MC_ACRO_EXPO 0.6\n'
            'param set MC_ACRO_R_MAX 600\n'
            'param set MC_ACRO_P_MAX 500\n'
            'param set MC_ACRO_Y_MAX 360\n'
            'param set IMU_GYRO_CUTOFF 60\n'
            'param set IMU_DGYRO_CUTOFF 40\n'
            'param set IMU_ACCEL_CUTOFF 35\n'
        )
        if world_meta is not None:
            east,north,up=world_meta['magnetic_enu_tesla']
            if not all(math.isfinite(value) for value in (east,north,up)) or math.hypot(east,north)<=0:
                raise ValueError('World磁场缺少有效水平分量，不能确定同源磁偏角')
            # HIL磁场来自World；不能再以另一地磁模型的偏角解释该测量。
            declination=math.degrees(math.atan2(east,north))
            stream.write(f'param set EKF2_DECL_TYPE 0\nparam set EKF2_MAG_DECL {declination:.17g}\n')
        # 四转子统一采用PX4默认效能尺度，KM物理比例匹配1313N 13寸桨实测值。
        # CT*|KM|约0.23102，大于PX4的0.05弱效能阈值，保留偏航分配通道。
        for i,(position,sign) in enumerate(zip(positions,(1,1,-1,-1))):
            stream.write(f'param set PWM_MAIN_FUNC{i+1} {101+i}\n')
            for axis,value in zip(('PX','PY','PZ'),position): stream.write(f'param set CA_ROTOR{i}_{axis} {value:.17g}\n')
            for axis,value in (('AX',0),('AY',0),('AZ',-1),('CT',6.5),('KM',sign*.035541240583422)):
                stream.write(f'param set CA_ROTOR{i}_{axis} {value:.17g}\n')
    return output


def load_script(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def business_python(args,assets):
    if os.environ.get('GIMBAL_PYTHON'): return os.environ['GIMBAL_PYTHON']
    if args.aircraft_model=='rocket_zhongke_d80':
        candidate=assets/'models/gimbals/.venv-zhongke-d80/bin/python'
    elif args.aircraft_model in ('rocket_aisheng_d75','rocket_aisheng_d65','rocket_jielian_a2416a','rocket_hf_2603'):
        candidate=assets/'.venv-linux/bin/python'
    else: return sys.executable
    return str(candidate) if os.access(candidate,os.X_OK) else sys.executable


def advertise_host(value):
    if value: return value
    # 沿用原入口：查询主默认路由接口，不向公网地址发包选择代理虚拟接口。
    try:
        route=subprocess.run(['ip','-o','-4','route','show','to','default'],capture_output=True,text=True,timeout=2)
        fields=route.stdout.splitlines()[0].split()
        interface=fields[fields.index('dev')+1]
        addresses=subprocess.run(['ip','-o','-4','addr','show','dev',interface,'scope','global'],capture_output=True,text=True,timeout=2)
        parts=addresses.stdout.splitlines()[0].split()
        return parts[parts.index('inet')+1].split('/')[0]
    except (OSError,ValueError,IndexError,subprocess.TimeoutExpired): return '127.0.0.1'


def write_instance_config(path,config,paths,metadata,index,endpoints,run,*,aircraft_id=None):
    ident=index+1 if aircraft_id is None else int(aircraft_id)
    instance=ident-1
    entry=metadata['models'][index]
    # CJ Ground以CG高度比较支撑面，名义底部参考需由装配定义，不能用实际出生高度替代。
    parameters=json.loads((Path(entry['generated_model_dir'])/'parameters.json').read_text())
    spawn_pose=[float(value) for value in parameters['simulation']['spawn_pose'].split()]
    if len(spawn_pose)!=6 or not all(math.isfinite(value) for value in spawn_pose) or spawn_pose[2]<=0:
        raise ValueError('装配名义支撑高度无效')
    spawn_z=spawn_pose[2]
    values=configparser.ConfigParser(interpolation=None)
    values['model']={'library':str(paths['library']),'cg_flu_m':','.join(map(str,entry['cg_model_flu_m'])),
                     'sensor_flu_m':','.join(map(str,entry['imu']['position_base_flu'])),
                     'ground_reference_flu_m':f'0,0,{-spawn_z:.17g}',
                     'gps_flu_m':','.join(map(str,entry['gps']['position_base_flu']))}
    values['instance']={'index':str(instance),'model_name':entry['model'],'socket':str(endpoints[index]),
                       'log':str(run/'logs'/f'cj_{ident}.jsonl'),'ready_file':str(run/f'worker_{ident}.ready.json'),
                       'px4_host':'127.0.0.1','px4_port':str(config.getint('network','px4_port_base')+instance),
                       'udp_host':config.get('network','bind_host'),'udp_port':str(config.getint('network','cj_port_base')+instance),
                       'platform_metadata_path':str(run/'world_metadata.json')}
    values['environment']={'world_path':str(run/'world.sdf'),'platform_metadata_path':str(run/'world_metadata.json')}
    if config.has_section('hil'): values['hil']=dict(config['hil'])
    with path.open('x',encoding='utf-8') as output:
        output.write('# 本次逐机运行配置。\n');values.write(output)


def prepare_run(args,config,paths,registry):
    run,assets=registry.directory,paths['assets_root']
    component,subdir,target,_,_=MODELS[args.aircraft_model]
    gimbal_source=assets/'models/gimbals'/component/subdir
    gimbal_build,scenario_build=run/'build/gimbal',run/'build/scenario'
    registry.run('configure_gimbal',['cmake','-S',gimbal_source,'-B',gimbal_build,'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=OFF'])
    registry.run('build_gimbal',['cmake','--build',gimbal_build,'--target',target,'-j2'])
    registry.run('configure_services',['cmake','-S',SCENE/'gui','-B',scenario_build,'-DCMAKE_BUILD_TYPE=Release','-DBUILD_TESTING=OFF',
                                      '-DSCENARIO02_BUILD_GUI='+('ON' if args.gui else 'OFF')])
    command=['cmake','--build',scenario_build,'-j2']
    if not args.gui: command.extend(['--target','CollisionMonitor','TargetTrajectory'])
    registry.run('build_services',command)
    if args.gui:
        registry.run('configure_world_gui',['cmake','-S',assets/'worlds'/WORLD/'gui','-B',run/'build/world_gui','-DCMAKE_BUILD_TYPE=Release'])
        registry.run('build_world_gui',['cmake','--build',run/'build/world_gui','-j2'])
    for key in ('backend','driver'):
        if not paths[key].is_file(): raise ValueError('请先独立构建私有后端：'+str(paths[key]))
    environment_plugin=paths['driver'].parent/'libcj-gazebo-environment.so'
    if not environment_plugin.is_file(): raise ValueError('缺少Gazebo环境插件：'+str(environment_plugin))
    original=load_script('cj_original_prepare',SCENE/'prepare_world.py')
    aircraft_ids=selected_aircraft_ids(args)
    target_names=[*(f'{args.aircraft_model}_{ident}' for ident in aircraft_ids),*original.SIM_TRUTH_DYNAMIC_TARGETS]
    generated,aircraft,endpoints=[],[],[]
    for ident in aircraft_ids:
        instance=ident-1;directory=run/'generated'/str(ident)/args.aircraft_model
        command=[business_python(args,assets) if args.aircraft_model=='rocket_zhongke_d80' else sys.executable,
                 '-B',assets/'assembledmodels'/args.aircraft_model/'tools/generate_dynamic_model.py',
                 '--output-dir',directory,'--topic-prefix',f'/uav_{ident}/pod']
        if args.aircraft_model=='rocket_zhongke_d80':
            command.extend(['--config',assets/'models/gimbals/zhongke-d80/parameters.ini','--model',f'{args.aircraft_model}_{ident}',
              '--aircraft-id',str(ident),'--world',WORLD,
              '--udp-bind','0.0.0.0','--udp-port',str(8880+instance),'--rtsp-bind','0.0.0.0',
              '--rtsp-port','8554','--rtsp-mount',f'/zhongke_d80_{ident}'])
            for name in target_names: command.extend(['--target-name',name])
        elif args.aircraft_model=='rocket_jielian_a2416a' and args.mount_pitch_deg is not None:
            command.extend(['--mount-pitch-deg',str(args.mount_pitch_deg)])
        registry.run(f'generate_{ident}',command);generated.append(directory)
        endpoint=LOCAL/'sockets'/f'{registry.token[:10]}_{ident}.sock'
        if len(str(endpoint).encode())>107 or endpoint.exists(): raise ValueError('CJ socket路径过长或已存在：'+str(endpoint))
        endpoint.parent.mkdir(parents=True,exist_ok=True);endpoints.append(endpoint)
        aircraft.append({'id':ident,'model':f'{args.aircraft_model}_{ident}','generated_model_dir':directory,
                         'source_socket':endpoint,'log':run/f'states_{ident}.csv',
                         'observer':run/f'observer_{ident}.json','schema':run/f'schema_{ident}.json'})
    original.prepare(assets/'worlds'/WORLD/'world.sdf',run/'world_original.sdf',
                     [(ident,p/'model.sdf') for ident,p in zip(aircraft_ids,generated)],target_control=args.gui,
                     tracking_backend=args.tracking_backend,enable_aircraft_collision=args.enable_collision,
                     model_basename=args.aircraft_model,wind_speed=args.wind_speed,wind_direction=args.wind_direction)
    try:
        from .prepare_runtime_world import prepare_runtime_world
    except ImportError:
        from prepare_runtime_world import prepare_runtime_world
    metadata=prepare_runtime_world(run/'world_original.sdf',run/'world.sdf',aircraft,
      engine_path=paths['backend'],driver_path=paths['driver'],environment_plugin_path=environment_plugin,
      step_s=config.getfloat('simulation','step_s'),metadata_path=run/'world_metadata.json',assets_root=assets,
      parallel_requests=config.getboolean('simulation','parallel_requests',fallback=True))
    airframe=copy_px4_etc(paths['px4_etc'],run/'etc',generated[0],args.aircraft_model,metadata['world_meta'])
    (run/'aircraft_model').write_text(f'{args.aircraft_model}\n',encoding='utf-8')
    (run/'aircraft_ids').write_text(','.join(map(str,aircraft_ids))+'\n',encoding='utf-8')
    if args.aircraft_model=='rocket_jielian_a2416a':
        eff_pitch=args.mount_pitch_deg if args.mount_pitch_deg is not None else 90.0
        (run/'mount_pitch_deg').write_text(f'{eff_pitch}\n',encoding='utf-8')
    for pos,ident in enumerate(aircraft_ids): write_instance_config(run/f'instance_{ident}.ini',config,paths,metadata,pos,endpoints,run,aircraft_id=ident)
    return metadata,endpoints,airframe,gimbal_build,scenario_build


def write_interfaces(args,run,assets):
    """保留原端口与地面站入口；仅生成本次运行文件，不自动启动地面站。"""
    (run/'ground_station').mkdir(exist_ok=True)
    with (run/'interfaces.tsv').open('x',newline='',encoding='utf-8') as output:
        writer=csv.writer(output,delimiter='\t',lineterminator='\n')
        prefix=['aircraft_id','model','mavsdk_udp']
        if args.aircraft_model=='rocket_two_axis_pod': columns=['gimbal_udp','dyt_udp','rtsp_url']
        elif args.aircraft_model=='rocket_zhongke_d80': columns=['control_udp','zhongke_binary_udp','json_forward_udp','rtsp_url']
        elif args.aircraft_model=='rocket_hf_2603': columns=['control_tcp','hf2603_binary_udp','json_forward_udp','rtsp_url']
        else: columns=['control_tcp','aisheng_binary_udp','json_forward_udp','rtsp_url']
        if args.aircraft_model=='rocket_jielian_a2416a': columns.append('ground_station_config')
        writer.writerow(prefix+columns)
        for ident in selected_aircraft_ids(args):
            i=ident-1;host=args.advertise_host
            control=MODELS[args.aircraft_model][4]+i
            if args.aircraft_model=='rocket_two_axis_pod':
                url=f'rtsp://{host}:8554/two_axis_pod_{ident}'
                gcs=['bash',str(assets/'models/gimbals/two_axis_pod/ground_station/run.sh'),'--no-manage-bridge',
                     '--udp-host',host,'--udp-port',str(control),'--aircraft-id',str(ident),
                     '--rtsp-port','8554','--mount','/two_axis_pod','--decoder','nvdec']
            elif args.aircraft_model=='rocket_zhongke_d80':
                url=f'rtsp://{host}:8554/zhongke_d80_{ident}'
                gcs=[business_python(args,assets),str(assets/'models/gimbals/zhongke-d80/ground_station/ground_station.py'),
                     '--config',str(assets/'models/gimbals/zhongke-d80/parameters.ini'),'--udp-host',host,'--udp-port',str(control),
                     '--forward-host',host,'--forward-port',str(9100+i),'--binary-forward-host',host,
                     '--binary-forward-port',str(9000+i),'--rtsp-url',url]
            elif args.aircraft_model=='rocket_aisheng_d75':
                url=f'rtsp://{host}:8554/aisheng_d75_{ident}'
                gcs=[business_python(args,assets),str(assets/'models/gimbals/aisheng-d75/ground_station/main.py'),
                     '--host',host,'--control-port',str(control),'--forward-host',host,'--forward-port',str(9100+i),
                     '--binary-forward-host',host,'--binary-forward-port',str(9000+i),'--rtsp-url',url]
            elif args.aircraft_model=='rocket_aisheng_d65':
                url=f'rtsp://{host}:8554/aisheng_d65_{ident}'
                gcs=[business_python(args,assets),str(assets/'models/gimbals/aisheng-d65/ground_station/main.py'),
                     '--host',host,'--control-port',str(control),'--forward-host',host,'--forward-port',str(9100+i),
                     '--binary-forward-host',host,'--binary-forward-port',str(9000+i),'--rtsp-url',url]
            elif args.aircraft_model=='rocket_hf_2603':
                url=f'rtsp://{host}:8554/hf_2603_{ident}'
                gcs=[business_python(args,assets),str(assets/'models/gimbals/hf-2603/ground_station/main.py'),
                     '--host',host,'--control-port',str(control),'--forward-host',host,'--forward-port',str(9100+i),
                     '--binary-forward-host',host,'--binary-forward-port',str(9000+i),'--rtsp-url',url]
            else:
                url=f'rtsp://{host}:8554/jielian_a2416a_{ident}'
                ini=configparser.ConfigParser(interpolation=None)
                ini['network']={'host':host,'port':str(control)}
                ini['forward']={'ip':host,'port':str(9100+i)}
                ini['binary_forward']={'ip':host,'port':str(9000+i)}
                ini['video']={'rtsp_url':url,'width':'1920','height':'1080','fps':'25'}
                ini['display']={'width':'960','height':'540','window_title':f'A2416A 捷联导引头地面站 · 飞机 {ident}'}
                station=run/'ground_station'/f'aircraft_{ident}.ini'
                with station.open('x',encoding='utf-8') as config_out:
                    config_out.write('# 本次CJ运行的地面站网络配置；原资产配置不变。\n');ini.write(config_out)
                gcs=['bash',str(assets/'models/gimbals/jielian-A2416A/ground_station/run.sh'),'--config',str(station)]
            config_path=str(run/'ground_station'/f'aircraft_{ident}.ini') if args.aircraft_model=='rocket_jielian_a2416a' else ''
            endpoint=f'{"tcp" if args.aircraft_model in TCP_CONTROL_MODELS else "udp"}://{host}:{control}'
            row=[ident,f'{args.aircraft_model}_{ident}',14580+i,control,9000+i]
            if args.aircraft_model!='rocket_two_axis_pod': row.append(9100+i)
            row.append(url)
            if args.aircraft_model=='rocket_jielian_a2416a': row.append(config_path)
            writer.writerow(row)
            write_json(run/'ground_station'/f'command_{ident}.json',{'command':gcs,'rtsp_url':url})
            print(f'飞机{ident}：MAVSDK udpout://{host}:{14580+i}；控制 {endpoint}；视频 {url}',flush=True)


def start_services(args,config,paths,registry,metadata,endpoints,airframe,gimbal_build,scenario_build):
    aircraft_ids=selected_aircraft_ids(args)
    run,assets=registry.directory,paths['assets_root']
    env=dict(os.environ,GZ_PARTITION=registry.data['partition'],GZ_IP='127.0.0.1',
      GZ_SIM_RESOURCE_PATH=':'.join([str(run/'generated'/str(ident)) for ident in aircraft_ids]+
        [str(assets/p) for p in ('assembledmodels','models/vehicles','models/gimbals')]),
      GZ_SIM_SYSTEM_PLUGIN_PATH=':'.join(map(str,[paths['driver'].parent,gimbal_build/'lib',scenario_build/'target-system-plugins'])))
    server_config=run/'server.config';server_config.write_text('<server_config><plugins/></server_config>\n')
    env['GZ_SIM_SERVER_CONFIG_PATH']=str(server_config)
    startup=config.getfloat('runtime','startup_timeout_s')
    for ident in aircraft_ids: registry.spawn(f'worker_{ident}',[sys.executable,'-B',ROOT/'cj_worker.py','--instance-config',run/f'instance_{ident}.ini'],env)
    for ident in aircraft_ids: registry.wait_file(run/f'worker_{ident}.ready.json',startup)
    for ident in aircraft_ids:
        i=ident-1
        rootfs=run/f'rootfs_{ident}';rootfs.mkdir()
        px4env=dict(env,PX4_SIMULATOR='simulink',PX4_SIM_MODEL=f'gz_{args.aircraft_model}',
                   PX4_SYS_AUTOSTART=airframe.name.split('_',1)[0],
                   PX4_CJ_UDP_PORT=str(config.getint('network','px4_port_base')+i))
        registry.spawn(f'px4_{ident}',[paths['px4_bin'],'-d',run/'etc','-i',str(i),'-w',rootfs],px4env)
    registry.spawn('gazebo',['gz','sim','-r','-s','--headless-rendering','-v2',run/'world.sdf'],env)
    # 首Gazebo环境请求触发bootstrap HIL，不能先等首电机包或PX4完整启动。
    for ident in aircraft_ids: registry.wait_file(run/f'observer_{ident}.json',startup)
    for ident in aircraft_ids: registry.wait_log(f'px4_{ident}','Startup script returned successfully',startup)
    component,subdir,_,udp_bridge,control_base=MODELS[args.aircraft_model]
    controller=assets/'models/gimbals'/component/subdir
    python=business_python(args,assets)
    original=load_script('cj_targets_prepare',SCENE/'prepare_world.py')
    target_names=[*(f'{args.aircraft_model}_{ident}' for ident in aircraft_ids),*original.SIM_TRUTH_DYNAMIC_TARGETS]
    for pos,ident in enumerate(aircraft_ids):
        i=ident-1;prefix=f'/uav_{ident}/pod'
        bridge_env=dict(env)
        registry.run(f'payload_px4_{ident}',[paths['px4_bin'].parent/('px4-'+udp_bridge),'--instance',str(i),'start','-p',str(9000+i)],env=env)
        marker=('listening for Aisheng JSON on UDP 0.0.0.0:' if args.aircraft_model=='rocket_two_axis_pod' else
                '中科原始遥测接收已就绪 UDP 0.0.0.0:' if args.aircraft_model=='rocket_zhongke_d80' else
                'HF-2603 原始遥测接收已就绪 UDP 0.0.0.0:' if args.aircraft_model=='rocket_hf_2603' else
                '艾晟原始遥测接收已就绪 UDP 0.0.0.0:')+str(9000+i)
        registry.wait_log(f'px4_{ident}',marker,startup)
        registry.run(f'payload_status_{ident}',[paths['px4_bin'].parent/('px4-'+udp_bridge),'--instance',str(i),'status'],env=env)
        if pos==0 and args.aircraft_model in TCP_CONTROL_MODELS:
            stream_prefix={'rocket_aisheng_d75':'/aisheng_d75','rocket_aisheng_d65':'/aisheng_d65',
                           'rocket_hf_2603':'/hf_2603','rocket_jielian_a2416a':'/jielian_a2416a'}[args.aircraft_model]
            stream_args=[]
            for s_ident in aircraft_ids:
                stream_args.extend(['--stream',f'{stream_prefix}_{s_ident}:{7001+s_ident-1}'])
            rtsp_env=dict(bridge_env)
            if args.aircraft_model=='rocket_aisheng_d75':
                rtsp_script=assets/'models/gimbals/aisheng-d75/gateway/rtsp_server.py'
                rtsp_marker='RTSP 服务已启动'
            elif args.aircraft_model=='rocket_aisheng_d65':
                rtsp_script=assets/'models/gimbals/aisheng-d65/gateway/rtsp_server.py'
                rtsp_marker='RTSP 服务已启动'
            elif args.aircraft_model=='rocket_hf_2603':
                rtsp_script=assets/'models/gimbals/hf-2603/gateway/rtsp_server.py'
                rtsp_marker='RTSP 服务已启动'
            else:
                rtsp_env['PYTHONPATH']=str(controller)
                rtsp_script=controller/'video/rtsp_server.py'
                rtsp_marker='A2416A RTSP服务：'
            registry.spawn('rtsp',[python,'-u',rtsp_script,'--rtsp-port','8554',*stream_args],rtsp_env)
            registry.wait_log('rtsp',rtsp_marker,startup)
        if args.aircraft_model=='rocket_two_axis_pod':
            bridge_env['GIMBAL_RUNDIR']=str(run/f'gimbal_{ident}')
            command=[python,'-u',controller/'service/gimbal_bridge.py','--world',WORLD,'--gimbal-model',f'{args.aircraft_model}_{ident}',
                     '--topic-prefix',prefix,'--image-topic',prefix+'/image','--udp-port',str(control_base+i),
                     '--rtsp-port','8554','--mount','/two_axis_pod','--aircraft-id',str(ident),'--encoder','nvenc']
        elif args.aircraft_model=='rocket_zhongke_d80':
            command=[python,'-u',controller/'service/gimbal_bridge.py','--config',assets/'models/gimbals/zhongke-d80/parameters.ini',
                     '--model',f'{args.aircraft_model}_{ident}','--aircraft-id',str(ident),'--world',WORLD,
                     '--topic-prefix',prefix,'--image-topic',prefix+'/image',
                     '--udp-bind','0.0.0.0','--udp-port',str(control_base+i),'--rtsp-bind','0.0.0.0',
                     '--rtsp-port','8554','--rtsp-mount',f'/zhongke_d80_{ident}']
            for name in target_names: command.extend(['--target-name',name])
        elif args.aircraft_model=='rocket_aisheng_d75':
            command=[python,'-u',assets/'models/gimbals/aisheng-d75/gateway/main.py','--control-host','0.0.0.0',
                     '--control-port',str(control_base+i),'--topic-prefix',prefix,'--image-topic',prefix+'/image',
                     '--tele-image-topic',prefix+'/image_tele','--video','--external-rtsp','--video-port',str(7001+i),
                     '--rtsp-port','8554','--rtsp-mount',f'/aisheng_d75_{ident}','--verbose']
        elif args.aircraft_model=='rocket_aisheng_d65':
            command=[python,'-u',assets/'models/gimbals/aisheng-d65/gateway/main.py','--control-host','0.0.0.0',
                     '--control-port',str(control_base+i),'--topic-prefix',prefix,'--image-topic',prefix+'/image',
                     '--tele-image-topic',prefix+'/image_tele','--video','--external-rtsp','--video-port',str(7001+i),
                     '--rtsp-port','8554','--rtsp-mount',f'/aisheng_d65_{ident}','--verbose']
        elif args.aircraft_model=='rocket_hf_2603':
            command=[python,'-u',assets/'models/gimbals/hf-2603/gateway/main.py','--control-host','0.0.0.0',
                     '--control-port',str(control_base+i),'--topic-prefix',prefix,'--image-topic',prefix+'/image',
                     '--video','--external-rtsp','--video-port',str(7001+i),
                     '--rtsp-port','8554','--rtsp-mount',f'/hf_2603_{ident}','--verbose']
        else:
            bridge_env['PYTHONPATH']=str(controller)
            command=[python,'-u',controller/'gateway/main.py','--host','0.0.0.0','--port',str(control_base+i),
                     '--topic-prefix',prefix,'--image-topic',prefix+'/image','--rtp-host','127.0.0.1',
                     '--rtp-port',str(7001+i),'--verbose']
        payload=registry.spawn(f'payload_{ident}',command,bridge_env)
        if args.aircraft_model in ('rocket_aisheng_d75','rocket_aisheng_d65','rocket_hf_2603'):
            # 原网关允许切换镜头或管理子进程；有界宽限期间不误判。
            registry.watch_child_module(payload,'gateway.video_worker')
        markers={'rocket_two_axis_pod':('遥测/指令服务','RTSP 服务已启动'),
                 'rocket_zhongke_d80':('中科网关启动','中科RTSP已启动'),
                 'rocket_aisheng_d75':('网关启动','RTSP 视频：'),
                 'rocket_aisheng_d65':('网关启动','RTSP 视频：'),
                 'rocket_hf_2603':('hf-2603 二进制 TCP 网关监听','RTSP 视频：'),
                 'rocket_jielian_a2416a':('A2416A网关：','A2416A H.264视频：')}
        for marker in markers[args.aircraft_model]: registry.wait_log(f'payload_{ident}',marker,startup)
    registry.spawn('target_manager',[sys.executable,'-u',SCENE/'target_manager.py','--world',WORLD,'--runtime-dir',run,
                    '--assets-root',assets,'--qgc-address',args.target_qgc_address,'--mavlink-system-id',str(args.target_sysid)],env)
    registry.wait_log('target_manager','靶机管理服务已就绪',startup)
    collision=[sys.executable,'-u',SCENE/'collision_manager.py','--aircraft-ids',','.join(map(str,aircraft_ids)),'--px4-bin',paths['px4_bin'],
               '--metadata',assets/'worlds'/WORLD/'metadata.json','--event-log',run/'logs/collision-events.jsonl']
    if args.enable_collision: collision.append('--enable-collision')
    registry.spawn('collision_manager',collision,env)
    registry.wait_log('collision_manager','碰撞致损服务已就绪',startup)
    if args.gui:
        registry.spawn('radar_manager',[sys.executable,'-u',SCENE/'radar_manager.py','--world',WORLD,
                        '--metadata',assets/'worlds'/WORLD/'metadata.json'],env)
        registry.wait_log('radar_manager','雷达管理服务已就绪',startup)
        registry.spawn('gui',['gz','sim','-g','-v2'],dict(env,GZ_GUI_PLUGIN_PATH=f'{scenario_build}:{run/"build/world_gui"}'))
    write_interfaces(args,run,assets)


def execute(args,config,paths,model,workspace):
    args.advertise_host=advertise_host(args.advertise_host)
    LOCAL.mkdir(exist_ok=True)
    with (LOCAL/'launch.lock').open('a') as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: raise RuntimeError('CJ正式入口已在运行，拒绝重复启动')
        token=uuid.uuid4().hex;name=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+token[:8]
        run=paths['run_root']/name;run.mkdir(parents=True,exist_ok=False)
        registry=Registry(run,token,'cj_runtime_'+token,config.getfloat('runtime','shutdown_timeout_s'))
        write_json(LOCAL/'active.json',{'run':str(run),'run_token':token,'uid':os.getuid()})
        with (run/'effective.ini').open('x',encoding='utf-8') as output: config.write(output)
        status,failure='failed',None
        try:
            # 每次运行保留并使用自己的模型二进制；后续替换构建目录的.so不会覆盖正在用的映射。
            source_library=paths['library']
            model_dir=run/'model';model_dir.mkdir()
            snapshot=model_dir/'libcj_plant.so'
            shutil.copyfile(source_library,snapshot)
            try:
                from .model import inspect_model
            except ImportError:
                from model import inspect_model
            model=inspect_model(snapshot)
            paths={**paths,'library':snapshot}
            write_json(run/'provenance.json',{'model':model,'source_library':str(source_library),'library_sha256':digest(snapshot),
          'project_sources_at_start':{str(path.relative_to(PX4_ROOT)):digest(path) for path in
            (ROOT.parent/'model_source/CJ_Gazebo_Plant.slx',ROOT.parent/'model_source/Model_CJ.slx',
             ROOT.parent/'model_source/library/library.slx',ROOT.parent/'model_source/Init_CJ.m',
             ROOT.parent/'model_source/Init_Geom.m',ROOT.parent/'model_source/Init_IC.m',
             ROOT.parent/'model_source/Motordata_AllParams_KV380_1313.mat',
             ROOT.parent/'model_source/CJ data/data source/旋翼/Scaled_1313NPropeller_Data.csv',
             ROOT.parent/'model_source/generated/linux_ert/code/CJ_Gazebo_Plant_ert_rtw/CJ_Gazebo_Plant.c',
             ROOT.parent/'model_source/generated/linux_ert/code/CJ_Gazebo_Plant_ert_rtw/CJ_Gazebo_Plant_data.c') if path.is_file()},
          'configuration_sha256':digest(args.config),'options':{k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()},
              'workspace':{k:{f:str(v) if isinstance(v,Path) else v for f,v in item.items()} for k,item in workspace.items()}})
            prepared=prepare_run(args,config,paths,registry)
            start_services(args,config,paths,registry,*prepared)
            registry.save(status='running')
            print(f'CJ独立协调进程运行中：{run}',flush=True)
            while not (run/'stop.request').exists(): registry.ensure_alive();time.sleep(.1)
            status='stopped'
        except (KeyboardInterrupt,InterruptedError): status='stopped'
        except BaseException as error:
            if (run/'stop.request').exists(): status='stopped'
            else: failure=str(error);raise
        finally:
            results=registry.close(status,failure)
            for endpoint in LOCAL.glob(f'sockets/{token[:10]}_*.sock'): endpoint.unlink(missing_ok=True)
            if any(item['status'] in ('still_running','failed_to_reap','cleanup_failed') for item in results):
                raise RuntimeError('部分登记进程未回收，见processes.json')
    return 0


def main(argv=None):
    arguments=list(sys.argv[1:] if argv is None else argv)
    if sum(item=='--simulink' or item.startswith('--simulink=') for item in arguments)>1:
        print('ERROR: --simulink只能指定一次',file=sys.stderr);return 2
    parser=argument_parser()
    args=parser.parse_args(arguments)
    if not args.simulink:
        parser.error('CJ独立入口需要--simulink；原模式请使用start.sh并省略该开关')
    try:
        args.aircraft_ids=resolve_aircraft_ids(args.count,args.aircraft_ids)
        args.count=len(args.aircraft_ids)
    except ValueError as error:
        print(f'ERROR: {error}',file=sys.stderr);return 2
    try: return execute(args,*preflight(args))
    except Exception as error:
        print(f'ERROR: CJ正式链路尚未就绪或启动失败：{error}；未切换到旧动力学。',file=sys.stderr);return 1


def _signal(signum,frame): raise InterruptedError(f'收到停止信号{signum}')


if __name__=='__main__':
    signal.signal(signal.SIGTERM,_signal);signal.signal(signal.SIGINT,_signal)
    raise SystemExit(main())
