"""生成并运行独立运动学基座验收场景，不调用正式场景 start/stop。"""
from __future__ import annotations
import argparse
import copy
from contextlib import contextmanager
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parent))
from check_workspace import assert_workspace

MODELS={
 'rocket_aisheng_d75':('aisheng-d75','controller','gz-aisheng-d75-controller'),
 'rocket_two_axis_pod':('two_axis_pod','controller','gz-two-axis-pod-controller'),
 'rocket_zhongke_d80':('zhongke-d80','controller','gz-zhongke-d80-controller'),
 'rocket_jielian_a2416a':('jielian-A2416A','','gz-jielian-a2416a-controller'),
}

def text(parent,tag,value):
    node=parent.find(tag)
    if node is None:node=ET.SubElement(parent,tag)
    node.text=str(value);return node

def pose(value):
    numbers=[float(x) for x in (value or '0 0 0 0 0 0').split()]
    return numbers[:3],numbers[3:]

def rotate(rpy,v):
    r,p,y=rpy;cr,sr=math.cos(r),math.sin(r);cp,sp=math.cos(p),math.sin(p);cy,sy=math.cos(y),math.sin(y)
    x=v[0]; yy=cr*v[1]-sr*v[2];z=sr*v[1]+cr*v[2]
    xx=cp*x+sp*z;zz=-sp*x+cp*z
    return [cy*xx-sy*yy,sy*xx+cy*yy,zz]

def sha(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()


def stop_process(process):
    """只回收本次新建的进程组，失去响应时仍保证最终退出。"""
    for sig,timeout in [(signal.SIGINT,8),(signal.SIGTERM,5),(signal.SIGKILL,5)]:
        if process.poll() is not None:return
        try:os.killpg(process.pid,sig)
        except ProcessLookupError:pass
        try:process.wait(timeout=timeout);return
        except subprocess.TimeoutExpired:continue
    raise RuntimeError('无法回收独立进程组：'+str(process.pid))

def configure(args,workspace,dest):
    assets=workspace['assets']['root'];component,subdir,library=MODELS[args.model]
    gimbal_source=assets/'models/gimbals'/component/subdir
    gimbal_build=ROOT/'_local/build_gimbals'/component
    if not args.prepare_only:
        subprocess.run([sys.executable,'-B',str(ROOT/'build.py')],check=True)
        subprocess.run(['cmake','-S',str(gimbal_source),'-B',str(gimbal_build),'-DBUILD_TESTING=OFF','-DCMAKE_BUILD_TYPE=Release'],check=True)
        subprocess.run(['cmake','--build',str(gimbal_build),'--target',library,'-j2'],check=True)
    engine=ROOT/'_local/build/lib/libcj-physics-dartsim-plugin.so'
    driver=ROOT/'_local/build/lib/libcj-kinematic-driver.so'
    gimbal=gimbal_build/'lib'/('lib'+library+'.so')
    sdf=ET.Element('sdf',version='1.10');world=ET.SubElement(sdf,'world',name='cj_kinematic')
    physics=ET.SubElement(world,'physics',name='physics',type='ignored')
    text(physics,'max_step_size',args.step);text(physics,'real_time_factor',1)
    dart=ET.SubElement(physics,'dart');text(dart,'collision_detector','bullet')
    for filename,name in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster'),('sensors','Sensors'),('contact','Contact')]:
        plugin=ET.SubElement(world,'plugin',filename='gz-sim-'+filename+'-system',name='gz::sim::systems::'+name)
        if name=='Physics':ET.SubElement(plugin,'engine',filename=str(engine))
        if name=='Sensors':text(plugin,'render_engine','ogre2')
    text(world,'gravity','0 0 -9.80665')
    scene=ET.SubElement(world,'scene');text(scene,'ambient','.7 .7 .7 1');text(scene,'background','.2 .3 .5 1')
    sun=ET.SubElement(world,'light',name='sun',type='directional');text(sun,'direction','-.4 .4 -.8');text(sun,'diffuse','.9 .9 .9 1')
    gui=ET.SubElement(world,'gui',fullscreen='false')
    view=ET.SubElement(gui,'plugin',filename='MinimalScene',name='3D View')
    for tag,value in [('engine','ogre2'),('scene','scene'),('camera_pose','2 -2 6.5 0 .45 2.35')]:text(view,tag,value)
    clip=ET.SubElement(view,'camera_clip');text(clip,'near',.005);text(clip,'far',1000)
    for filename,name in [('GzSceneManager','Scene Manager'),('InteractiveViewControl','View control'),('EntityTree','Entity tree'),('WorldControl','World control')]:ET.SubElement(gui,'plugin',filename=filename,name=name)
    # 非碰撞定位柱位于相机光路之外，便于人工找到厘米级吊舱。
    marker=ET.SubElement(world,'model',name='CJ_BASE_LOCATION_MARKER');text(marker,'static','true');text(marker,'pose','1 0 4.5 0 0 0')
    marker_link=ET.SubElement(marker,'link',name='locator');visual=ET.SubElement(marker_link,'visual',name='yellow_locator')
    geometry=ET.SubElement(visual,'geometry');cylinder=ET.SubElement(geometry,'cylinder');text(cylinder,'radius',.06);text(cylinder,'length',1)
    material=ET.SubElement(visual,'material');text(material,'ambient','1 .8 0 1');text(material,'diffuse','1 .8 0 1')
    aircraft=[];resource_paths=[];schedule=None
    for index in range(args.count):
        ident=index+1;model_name='g3_aircraft_'+str(ident);prefix='/cj/'+str(ident)+'/pod'
        if args.gui:
            display=ET.SubElement(gui,'plugin',filename='ImageDisplay',name='Camera '+str(ident))
            dock=ET.SubElement(display,'gz-gui')
            ET.SubElement(dock,'property',key='state',type='string').text='docked'
            text(display,'topic',prefix+'/image')
        generated=dest/'generated'/str(ident)/args.model
        generator=assets/'assembledmodels'/args.model/'tools/generate_dynamic_model.py'
        command=[sys.executable,'-B',str(generator),'--output-dir',str(generated),'--topic-prefix',prefix]
        subprocess.run(command,check=True,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
        model=ET.parse(generated/'model.sdf').find('model');model.set('name',model_name)
        offset=[index*8.,0.,0.];text(model,'pose',f'{offset[0]} 0 5 0 0 0')
        resource_paths.append(str(generated.parent))
        controllers=[p for p in model.findall('plugin') if 'controller' in p.get('filename','')]
        if len(controllers)!=1:raise RuntimeError('模型控制器数目不唯一')
        control=controllers[0];control.set('filename',str(gimbal))
        for plugin in list(model.findall('plugin')):
            if plugin is not control:model.remove(plugin)
        fixed=args.model=='rocket_jielian_a2416a'
        camera_link=control.findtext('camera_link') or control.findtext('sensor_link') or ('seeker_link' if fixed else 'camera_link')
        mount_link=control.findtext('mount_link') or camera_link
        sensor_name=control.findtext('camera_sensor') or control.findtext('camera_sensor_name') or 'camera'
        for field,value in [('command_topic',prefix+'/command'),('telemetry_topic',prefix+'/telemetry'),('command_result_topic',prefix+'/command_result'),('image_topic',prefix+'/image')]:text(control,field,value)
        if control.find('image_topic_tele') is not None:text(control,'image_topic_tele',prefix+'/image_tele')
        telemetry=control.find('telemetry_config')
        if telemetry is not None:telemetry.text=str(assets/'models/gimbals'/component/'controller/service/telemetry.json')
        for name in list(control.findall('sim_truth_target_name')):control.remove(name)
        target_name='g3_target_'+str(ident);text(control,'sim_truth_target_name',target_name)
        for link in model.findall('link'):
            if link.get('name') not in ('yaw_arm_link',camera_link):text(link,'gravity','false')
            for sensor in list(link.findall('sensor')):
                if sensor.get('type') not in ('camera','contact'):link.remove(sensor);continue
                if sensor.get('type')!='camera':continue
                text(sensor,'topic',prefix+('/image_tele' if 'tele' in sensor.get('name','') else '/image'))
                # 显式标定相机保留原分辨率，控制器配置中的内参也由该标定确定。
                if args.model in ('rocket_zhongke_d80','rocket_jielian_a2416a'):continue
                image=sensor.find('camera/image')
                sx=640/float(image.findtext('width'));sy=360/float(image.findtext('height'))
                intrinsics=sensor.find('camera/lens/intrinsics')
                if intrinsics is not None:
                    for field,scale in [('fx',sx),('cx',sx),('s',sx),('fy',sy),('cy',sy)]:
                        node=intrinsics.find(field)
                        if node is not None:node.text=str(float(node.text)*scale)
                text(sensor.find('camera/image'),'width',640);text(sensor.find('camera/image'),'height',360)
        camera=model.find("link[@name='"+camera_link+"']")
        if camera is None:raise RuntimeError('未找到相机link：'+camera_link)
        sensor=camera.find("sensor[@name='"+sensor_name+"']")
        if sensor is None:raise RuntimeError('未找到相机sensor：'+sensor_name)
        lp,lr=pose(camera.findtext('pose'));sp,sr=pose(sensor.findtext('pose'))
        ray=rotate(lr,rotate(sr,[1,0,0]));so=rotate(lr,sp)
        target_position=[offset[i]+[0,0,5][i]+lp[i]+so[i]+30*ray[i] for i in range(3)]
        limits={axis:[float(control.findtext(axis+'_min_deg') or -60),float(control.findtext(axis+'_max_deg') or (60 if axis=='yaw' else 30))] for axis in ['yaw','pitch']}
        rate=float(control.findtext('max_rate_dps') or 60)
        if schedule is None:
            upper=12+max(hi for lo,hi in limits.values())/rate+1
            lower=upper+max(hi-lo for lo,hi in limits.values())/rate+1
            reverse=lower+1.5;home=reverse+max(max(abs(lo),abs(hi)) for lo,hi in limits.values())/rate+5
            schedule={'track':[.5,12.],'upper':[12.,upper],'lower':[upper,lower],'reverse':[lower,reverse],'home':[reverse,home]}
        paths={key:f'{key}_{ident}'+('.csv' if key=='states' else '.json' if key=='observer' else '.jsonl') for key in ['states','observer','telemetry','commands','results']}
        if args.cj_input:
            paths.update(worker_log=f'cj_worker_{ident}.jsonl',worker_manifest=f'cj_worker_{ident}.manifest.json',
                         worker_socket=str(ROOT/f'_local/s{ident}_{os.getpid()}.sock'))
        drv=ET.SubElement(model,'plugin',filename=str(driver),name='cj_kinematic::Driver')
        for key,value in [('log',dest/paths['states']),('observer',dest/paths['observer']),('schema',dest/f'schema_{ident}.json'),('step_size',args.step),('mount_link',mount_link),('camera_link',camera_link),('camera_sensor_name',sensor_name),('position_offset',' '.join(map(str,offset))),('disturbance',str(not args.no_disturbance).lower())]:text(drv,key,value)
        if fixed:text(drv,'yaw_joint','');text(drv,'pitch_joint','')
        if args.source_csv:text(drv,'source_csv',args.source_csv.resolve())
        if args.cj_input:text(drv,'source_socket',paths['worker_socket'])
        world.append(model)
        target=ET.SubElement(world,'model',name=target_name);text(target,'static','true');text(target,'pose',' '.join(map(str,target_position))+' 0 0 0')
        targetlink=ET.SubElement(target,'link',name='body');visual=ET.SubElement(targetlink,'visual',name='target_visual');geo=ET.SubElement(visual,'geometry');text(ET.SubElement(geo,'box'),'size','2 2 .5');material=ET.SubElement(visual,'material');text(material,'ambient','1 .1 .1 1');text(material,'diffuse','1 .1 .1 1')
        aircraft.append({'id':ident,'model':model_name,'aircraft_model':args.model,'fixed':fixed,'prefix':prefix,'position_offset':offset,'root_link':'base_link','mount_link':mount_link,'camera_link':camera_link,'sensor_name':sensor_name,'target_name':target_name,'target_position':target_position,'limits':limits,'max_rate_dps':rate,'paths':paths})
    duration=args.duration or (14 if args.tracking_only or fixed else schedule['home'][1])
    source_input=args.source_csv or args.cj_input
    if source_input:
        with source_input.open() as f:rows=list(csv.DictReader(f))
        duration=float(rows[-1]['time']);schedule={'track':[.1,duration]}
    case={'name':args.name,'world':'cj_kinematic','step_s':args.step,'source':'cj' if args.cj_input else 'csv' if args.source_csv else 'synthetic','motion_stop_s':None if source_input else 10.,'duration_s':duration,'schedule':schedule,'aircraft':aircraft,'resource_paths':resource_paths,'workspace':{k:{**v,'root':str(v['root'])} for k,v in workspace.items()},'disturbance':not args.no_disturbance,'backend':str(engine),'driver':str(driver),'gimbal':str(gimbal),'prepared_only':args.prepare_only,'tracking_only':args.tracking_only,'gui':args.gui}
    case['source_sha256']={str(p.relative_to(ROOT)):sha(p) for p in ROOT.rglob('*') if p.is_file() and '_local' not in p.parts and '__pycache__' not in p.parts}
    if not args.prepare_only:
        case['library_sha256']={str(p):sha(p) for p in [engine,driver,engine.parent/'libcj-prescribed-state.so',gimbal]}
    if args.source_csv:case.update(source_csv=str(args.source_csv.resolve()),source_csv_sha256=sha(args.source_csv))
    if args.cj_input:case.update(cj_input=str(args.cj_input.resolve()),cj_input_sha256=sha(args.cj_input),cj_library=str(args.cj_library.resolve()),cj_library_sha256=sha(args.cj_library))
    ET.indent(sdf);ET.ElementTree(sdf).write(dest/'world.sdf',encoding='utf-8',xml_declaration=True)
    case['world_sha256']=sha(dest/'world.sdf')
    (dest/'case.json').write_text(json.dumps(case,ensure_ascii=False,indent=2)+'\n')
    return case


@contextmanager
def cj_workers(case,dest):
    """每机一个进程；只管理本次创建的进程和socket。"""
    workers=[]
    try:
        if case['source']=='cj':
            for aircraft in case['aircraft']:
                paths=aircraft['paths'];socket_path=Path(paths['worker_socket'])
                if socket_path.exists():raise RuntimeError('拒绝覆盖已有socket：'+str(socket_path))
                output=(dest/f"worker_{aircraft['id']}.log").open('x')
                command=[sys.executable,'-B',str(ROOT/'cj_worker.py'),'--socket',str(socket_path),'--input',case['cj_input'],'--library',case['cj_library'],'--log',str(dest/paths['worker_log'])]
                try:process=subprocess.Popen(command,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
                except Exception:output.close();raise
                workers.append((process,output,socket_path))
                deadline=time.monotonic()+15
                while not socket_path.exists():
                    if process.poll() is not None:raise RuntimeError('CJ进程启动失败，见worker日志')
                    if time.monotonic()>deadline:raise TimeoutError('CJ进程socket未就绪')
                    time.sleep(.05)
        yield
        for process,_,_ in workers:
            if process.wait(timeout=8)!=0:raise RuntimeError('CJ进程未正常关闭，见worker日志')
    finally:
        for process,output,socket_path in workers:
            try:stop_process(process)
            finally:output.close();socket_path.unlink(missing_ok=True)


def run(case,dest):
    try:
        with cj_workers(case,dest):run_scene(case,dest)
    except Exception as exc:
        path=dest/'run.json';report=json.loads(path.read_text()) if path.exists() else {}
        report.update(status='failed',error=str(exc));path.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        raise


def run_scene(case,dest):
    os.environ['GZ_PARTITION']='cj_kinematic_'+case['name']+'_'+str(os.getpid())
    assets=Path(case['workspace']['assets']['root'])
    os.environ['GZ_SIM_PHYSICS_ENGINE_PATH']=str(ROOT/'_local/build/lib')
    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH']=str(ROOT/'_local/build/lib')
    os.environ['GZ_SIM_RESOURCE_PATH']=':'.join([*case['resource_paths'],str(assets/'assembledmodels'),str(assets/'models/vehicles'),str(assets/'models/gimbals')])
    from gz.transport13 import Node
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.msgs10.image_pb2 import Image
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    node=Node();lock=threading.Lock();latest={'time':0.,'paused':False};data={};images={};publishers={};handles={};stopped_images=set()
    for aircraft in case['aircraft']:
        ident=aircraft['id'];data[ident]={};images[ident]=0
        for key in ['telemetry','commands','results']:handles[ident,key]=(dest/aircraft['paths'][key]).open('w')
        def telemetry(msg,ident=ident):
            with lock:data[ident]=json.loads(msg.data);handles[ident,'telemetry'].write(msg.data+'\n')
        def result(msg,ident=ident):
            with lock:handles[ident,'results'].write(msg.data+'\n')
        def image(msg,ident=ident):
            with lock:
                images[ident]+=1
                if images[ident] in [1,30,150,300]: (dest/f'image{ident}_{images[ident]}.pb').write_bytes(msg.SerializeToString())
                stamp=msg.header.stamp.sec+msg.header.stamp.nsec*1e-9
                if case['source']=='synthetic' and 10.5<=stamp<11.9 and ident not in stopped_images:
                    (dest/f'image{ident}_stopped.pb').write_bytes(msg.SerializeToString());stopped_images.add(ident)
        assert node.subscribe(StringMsg,aircraft['prefix']+'/telemetry',telemetry)
        assert node.subscribe(StringMsg,aircraft['prefix']+'/command_result',result)
        assert node.subscribe(Image,aircraft['prefix']+'/image',image)
        publishers[ident]=node.advertise(aircraft['prefix']+'/command',StringMsg)
    stats_file=(dest/'stats.jsonl').open('w')
    def stats(msg):
        with lock:
            latest.update(time=msg.sim_time.sec+msg.sim_time.nsec*1e-9,paused=msg.paused)
            stats_file.write(json.dumps({**latest,'wall_mono':time.monotonic()})+'\n')
    node.subscribe(WorldStatistics,'/world/cj_kinematic/stats',stats)
    seq=0;sent_home=set();last_phase=None;track_retry={};paused_at=set();pause_evidence=[]
    def send(ident,command):
        nonlocal seq
        seq+=1;command['request_id']=f'cj_{ident}_{seq}';msg=StringMsg();msg.data=json.dumps(command)
        publishers[ident].publish(msg);handles[ident,'commands'].write(json.dumps({'sim_time':latest['time'],'command':command})+'\n')
    # 先暂停启动，等全部实例的命令连接就绪再推进，防止短片段丢掉初始指令。
    serverlog=(dest/'server.log').open('w');cmd=['gz','sim',*([] if case['gui'] else ['-s']),'--headless-rendering','-v','2',str(dest/'world.sdf')]
    if case['source'] in ('csv','cj'):cmd[2:2]=['--iterations',str(round(case['duration_s']/case['step_s']))]
    process=subprocess.Popen(cmd,stdout=serverlog,stderr=subprocess.STDOUT,start_new_session=True)
    report={'status':'running','pid':process.pid,'command':cmd,'partition':os.environ['GZ_PARTITION']};(dest/'run.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    start=time.monotonic()
    def control(paused):
        p=subprocess.run(['gz','service','-s','/world/cj_kinematic/control','--reqtype','gz.msgs.WorldControl','--reptype','gz.msgs.Boolean','--timeout','3000','--req','pause: '+str(paused).lower()],capture_output=True,text=True,timeout=5)
        if p.returncode or 'true' not in p.stdout:raise RuntimeError('暂停控制失败：'+p.stdout+p.stderr)
        return p.stdout
    try:
        deadline=time.monotonic()+20
        while True:
            report['command_connections']={str(ident):p.has_connections() for ident,p in publishers.items()}
            if all(report['command_connections'].values()):break
            if process.poll() is not None:raise RuntimeError('Gazebo在连接建立前退出')
            if time.monotonic()>deadline:raise TimeoutError('各机命令话题连接未就绪')
            time.sleep(.05)
        report['startup_wall_seconds']=time.monotonic()-start
        report['reply_started']=control(False)
        report['control_clock']='minimum instance observer sim_time; stats fallback'
        while time.monotonic()-start<300:
            with lock:t=latest['time'];snapshot=copy.deepcopy(data)
            # 短片段可能在transport stats订阅建连前完成；observer直接取自每步driver。
            # 使用所有实例的已观测时间下界，不能让一机领先触发其他机的验收阶段。
            observations=[]
            for aircraft in case['aircraft']:
                try:observations.append(json.loads((dest/aircraft['paths']['observer']).read_text())['sim_time'])
                except (FileNotFoundError,json.JSONDecodeError,KeyError):break
            if len(observations)==len(case['aircraft']):
                t=max(t,min(observations))
                with lock:latest['time']=t
            if process.poll() is not None:
                if case['source'] in ('csv','cj') and process.returncode==0:break
                raise RuntimeError('Gazebo提前退出：'+str(process.returncode))
            if t>=case['duration_s']:break
            phase=next((key for key,span in case['schedule'].items() if span[0]<=t<span[1]),'track' if t<.5 else 'hold')
            for aircraft in case['aircraft']:
                ident=aircraft['id'];current=snapshot[ident]
                if not current:continue
                if aircraft['fixed']:
                    if ident not in sent_home:
                        send(ident,{'cmd':'recognition_on'});send(ident,{'cmd':'auto_lock_on'});sent_home.add(ident)
                    continue
                if phase=='track':
                    if ident not in sent_home:send(ident,{'cmd':'home'});sent_home.add(ident)
                    if t>.5 and current.get('mode')!='TRACK' and time.monotonic()>track_retry.get(ident,0):
                        if aircraft['aircraft_model']=='rocket_two_axis_pod':
                            # 该组件提供原有选框接口，遥测不提供候选框数组。
                            # 夹具目标沿初始光轴布置，直接在真实图像中心选框。
                            if current.get('frame',{}).get('seq',0)>0:
                                send(ident,{'cmd':'track','box':[.35,.35,.3,.3]})
                                track_retry[ident]=time.monotonic()+.5
                            continue
                        for candidate in current.get('truth_candidates',[]):
                            if candidate.get('valid') and candidate.get('name')==aircraft['target_name']:
                                frame=current.get('frame',{});width=frame.get('width') or current.get('image_width',0);height=frame.get('height') or current.get('image_height',0)
                                if width and height:
                                    x,y,w,h=candidate['box_px'];send(ident,{'cmd':'track','box':[x/width,y/height,w/width,h/height],'frame_seq':candidate['frame_seq']});track_retry[ident]=time.monotonic()+.5
                                    break
                elif phase in ['upper','lower','reverse']:
                    rate=aircraft['max_rate_dps']*(-1 if phase=='lower' else 1)
                    send(ident,{'cmd':'manual','yaw':rate,'pitch':rate})
                elif phase=='home' and last_phase!=phase:send(ident,{'cmd':'home'})
                elif phase=='hold' and last_phase!=phase:send(ident,{'cmd':'stop'})
            last_phase=phase
            if case['source'] in ('synthetic','cj'):
                for point in ([6.,10.5] if case['source']=='synthetic' else [.5]):
                    if t>=point and point not in paused_at:
                        evidence={'requested_time_s':point,'reply_paused':control(True),'samples':[]}
                        deadline=time.monotonic()+3;previous=None
                        while len(evidence['samples'])<2 and time.monotonic()<deadline:
                            observations={}
                            for aircraft in case['aircraft']:
                                try:observations[str(aircraft['id'])]=json.loads((dest/aircraft['paths']['observer']).read_text())
                                except (FileNotFoundError,json.JSONDecodeError):break
                            if len(observations)==len(case['aircraft']) and all(o.get('paused') for o in observations.values()):
                                sequences=tuple(o['seq'] for o in observations.values())
                                if sequences!=previous:
                                    sample={'wall_mono':time.monotonic(),'observers':observations}
                                    if case['source']=='cj':
                                        sample['workers']={}
                                        for aircraft in case['aircraft']:
                                            records=[json.loads(line) for line in (dest/aircraft['paths']['worker_log']).read_text().splitlines()]
                                            responses=[r for r in records if r.get('event')=='response']
                                            samples=[r for r in records if r.get('event')=='sample']
                                            sample['workers'][str(aircraft['id'])]={'responses':len(responses),'seq':responses[-1]['seq'] if responses else None,'sample_time_s':samples[-1]['sample_time_s'] if samples else None}
                                    evidence['samples'].append(sample);previous=sequences
                            time.sleep(.15)
                        evidence['reply_resumed']=control(False);pause_evidence.append(evidence);paused_at.add(point)
                        (dest/'pause_evidence.json').write_text(json.dumps(pause_evidence,ensure_ascii=False,indent=2)+'\n')
            time.sleep(.04)
        else:raise TimeoutError('300秒内未完成独立验收场景')
        report['status']='completed'
    except Exception as exc:
        report.update(status='failed',error=str(exc));raise
    finally:
        try:stop_process(process)
        finally:
            serverlog.close();report.update(image_counts=images,last_time_s=latest['time'],wall_seconds=time.monotonic()-start)
            (dest/'run.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            for handle in handles.values():handle.close()
            stats_file.close()
    print(json.dumps(report,ensure_ascii=False,indent=2))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name',required=True)
    parser.add_argument('--model',choices=MODELS,default='rocket_aisheng_d75')
    parser.add_argument('--step',type=float,choices=[.001,.004],default=.001)
    parser.add_argument('--count',type=int,choices=[1,2],default=1)
    source=parser.add_mutually_exclusive_group()
    source.add_argument('--source-csv',type=Path)
    source.add_argument('--cj-input',type=Path,help='23列CJ原始输入；每机独立进程按Gazebo请求调用动态库')
    parser.add_argument('--cj-library',type=Path,default=ROOT.parent/'g2/build_wind/libcj_g2_plant.so')
    parser.add_argument('--duration',type=float)
    parser.add_argument('--tracking-only',action='store_true')
    parser.add_argument('--no-disturbance',action='store_true')
    parser.add_argument('--prepare-only',action='store_true')
    parser.add_argument('--gui',action='store_true',help='人工验收时打开独立世界窗口')
    args=parser.parse_args()
    if not args.name or Path(args.name).name!=args.name or args.name in ['.','..']:parser.error('name必须是新的单层目录名')
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration<=0):parser.error('duration必须是正有限秒数')
    workspace=assert_workspace();dest=ROOT/'_local/runs'/args.name;dest.mkdir(parents=True,exist_ok=False)
    case=configure(args,workspace,dest)
    if not args.prepare_only:run(case,dest)
    print(dest)


if __name__=='__main__':main()
