"""在独立 partition 运行 G3，保存命令、遥测、图像和暂停证据。"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from check_workspace import assert_workspace

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('name')
    args = parser.parse_args()
    if not args.name or Path(args.name).name != args.name or args.name in ('.', '..'):
        parser.error('name 必须是 runs 下的单层目录名')
    workspace = assert_workspace()
    assets = workspace['assets']['root']
    dest = ROOT/'runs'/args.name
    if any((dest/name).exists() for name in ('states.csv','server.log','run.json','telemetry.jsonl')):
        parser.error('该运行已有数据，请使用新的 prepare --name，禁止覆盖原始记录')
    manifest_path=dest/'manifest.json'
    manifest=json.loads(manifest_path.read_text())
    # 输出目录独立于资产源码；每次启动先 configure，再按当前分支增量构建。
    subprocess.run(['cmake','-S',str(ROOT),'-B',str(ROOT/'build')],check=True)
    subprocess.run(['cmake','--build',str(ROOT/'build'),'--target','cj-g3-probe','-j2'],check=True)
    gimbal_source=assets/'models/gimbals/aisheng-d75/controller'
    subprocess.run(['cmake','-S',str(gimbal_source),'-B',str(ROOT/'build_gimbal'),
                    '-DBUILD_TESTING=OFF'],check=True)
    subprocess.run(['cmake','--build',str(ROOT/'build_gimbal'),
                    '--target','gz-aisheng-d75-controller','-j2'],check=True)
    # 构建后再次检查，禁止切换分支后继续启动。
    workspace = assert_workspace()
    manifest['运行仓库基线']={key:{**info,'root':str(info['root'])} for key,info in workspace.items()}
    manifest['world_sha256']=hashlib.sha256((dest/'world.sdf').read_bytes()).hexdigest()
    manifest['探针文件指纹']={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
        for p in [ROOT/'probe.cc',ROOT/'prepare.py',ROOT/'run_probe.py',ROOT/'build/lib/libcj-g3-probe.so',
                  ROOT/'build_gimbal/lib/libgz-aisheng-d75-controller.so']}
    manifest['吊舱控制器源码']=str(gimbal_source)
    manifest_path.write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    partition = 'cj_g3_' + args.name + '_' + str(os.getpid())
    os.environ['GZ_PARTITION'] = partition
    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = ':'.join([
        str(ROOT/'build/lib'), str(ROOT/'build_gimbal/lib')])
    os.environ['GZ_SIM_RESOURCE_PATH'] = ':'.join([str(ROOT/'assets'),str(assets/'models/gimbals'),
        str(assets/'models/vehicles'),str(assets/'assembledmodels')])
    from gz.transport13 import Node
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    node = Node()
    lock = threading.Lock()
    latest = {'time':0.,'telemetry':{},'image_count':0,'last_image':None}
    handles = {n:(dest/(n+'.jsonl')).open('w') for n in ['telemetry','results','commands','stats']}
    def telemetry(msg):
        with lock:
            latest['telemetry'] = json.loads(msg.data)
            handles['telemetry'].write(msg.data+'\n')
    def result(msg):
        with lock: handles['results'].write(msg.data+'\n')
    def stats(msg):
        with lock:
            latest['time'] = msg.sim_time.sec + msg.sim_time.nsec*1e-9
            handles['stats'].write(json.dumps({'time':latest['time'],'paused':msg.paused,'wall':time.monotonic()})+'\n')
    def image(msg):
        with lock:
            latest['image_count'] += 1
            latest['last_image'] = msg.SerializeToString()
            # 原始图像证据只保存少量帧，避免测试结果膨胀。
            if latest['image_count'] in [1,30,150,300]:
                (dest/f'image_{latest["image_count"]}.pb').write_bytes(msg.SerializeToString())
    assert node.subscribe(StringMsg,'/g3/pod/telemetry',telemetry)
    assert node.subscribe(StringMsg,'/g3/pod/command_result',result)
    assert node.subscribe(Image,'/g3/pod/image',image)
    assert node.subscribe(WorldStatistics,'/world/cj_g3/stats',stats)
    pub = node.advertise('/g3/pod/command',StringMsg)
    seq=0
    def send(command):
        nonlocal seq
        seq+=1
        command['request_id']=f'g3_{seq}'
        msg=StringMsg(); msg.data=json.dumps(command)
        pub.publish(msg)
        handles['commands'].write(json.dumps({'sim_time':latest['time'],'command':command})+'\n')
    server_log=(dest/'server.log').open('w')
    command=['gz','sim','-s','-r','--headless-rendering','-v','2',str(dest/'world.sdf')]
    process=subprocess.Popen(command,stdout=server_log,stderr=subprocess.STDOUT,start_new_session=True)
    status={'partition':partition,'command':command,'pid':process.pid,'状态':'运行中',
            '仓库基线':manifest['运行仓库基线']}
    (dest/'run.json').write_text(json.dumps(status,ensure_ascii=False,indent=2))
    started=time.monotonic(); locked=False; home=False; paused=False; pause_evidence={}
    last_phase=None; retry=0.
    try:
        while time.monotonic()-started < 180:
            if process.poll() is not None:
                raise RuntimeError(f'Gazebo 提前退出：{process.returncode}')
            with lock:
                t=latest['time']; data=latest['telemetry'].copy()
            if t>=20: break
            phase = 'track' if t<9 else 'stop' if t<10 else 'upper' if t<12 else 'lower' if t<15 else 'reverse' if t<17 else 'home'
            if phase=='track':
                if not home and data:
                    send({'cmd':'home'}); home=True
                target=data.get('target',{})
                if target.get('valid') and data.get('mode')=='TRACK': locked=True
                if t>.5 and data.get('mode')!='TRACK' and time.monotonic()>retry:
                    for c in data.get('truth_candidates',[]):
                        if c.get('valid') and c.get('name')=='g3_target':
                            frame=data.get('frame',{}); width=frame.get('width',0);height=frame.get('height',0)
                            if width and height:
                                x,y,w,h=c['box_px']
                                send({'cmd':'track','box':[x/width,y/height,w/width,h/height],'frame_seq':c['frame_seq']})
                                retry=time.monotonic()+.5
                                break
            elif phase=='stop' and last_phase!=phase: send({'cmd':'stop'})
            elif phase in ('upper','lower','reverse'):
                rate=-60 if phase=='lower' else 60
                send({'cmd':'manual','yaw':rate,'pitch':rate})
            elif phase=='home' and last_phase!=phase: send({'cmd':'home'})
            last_phase=phase
            if t>=6 and not paused:
                def control(value):
                    return subprocess.run(['gz','service','-s','/world/cj_g3/control','--reqtype','gz.msgs.WorldControl',
                        '--reptype','gz.msgs.Boolean','--timeout','3000','--req','pause: '+value],env=os.environ,
                        capture_output=True,text=True,timeout=6)
                p=control('true'); time.sleep(.2)
                with lock: before=latest['time']
                time.sleep(.4)
                with lock: after=latest['time']
                q=control('false')
                pause_evidence={'before':before,'after':after,'pause_reply':p.stdout,'resume_reply':q.stdout,
                    'pause_exit':p.returncode,'resume_exit':q.returncode}
                paused=True
            time.sleep(.05)
        else: raise TimeoutError('180 秒内未达到 20 秒仿真时间')
        status.update({'状态':'完成','跟踪曾有效':locked,'暂停恢复':pause_evidence,'末时刻':t})
    except Exception as exc:
        status.update({'状态':'失败','错误':str(exc),'末时刻':latest['time']})
        raise
    finally:
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try: process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGTERM)
                process.wait(timeout=5)
        server_log.close()
        with lock:
            status['图像帧数']=latest['image_count']
            if latest['last_image']: (dest/'image_last.pb').write_bytes(latest['last_image'])
        (dest/'run.json').write_text(json.dumps(status,ensure_ascii=False,indent=2))
        for handle in handles.values(): handle.close()
    print(json.dumps(status,ensure_ascii=False,indent=2))

if __name__=='__main__': main()
