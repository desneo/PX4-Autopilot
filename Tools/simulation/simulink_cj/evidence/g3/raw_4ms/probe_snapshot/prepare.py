"""生成独立 G3 夹具；只读现有场景，不修改资产仓库。"""
from pathlib import Path
import argparse
import copy
import hashlib
import json
import shutil
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
ASSETS = Path('/home/aeroarx/zsh/px4-gazebo-assets')
RUNTIME = Path('/tmp/px4-scenarios/02_rocket_two_axis_pod')

def text(parent, tag, value):
    node = parent.find(tag)
    if node is None:
        node = ET.SubElement(parent, tag)
    node.text = str(value)
    return node

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--name', default='raw_4ms')
    parser.add_argument('--step', type=float, default=.004)
    args = parser.parse_args()
    dest = ROOT / 'runs' / args.name
    dest.mkdir(parents=True, exist_ok=False)
    source = RUNTIME / 'generated/aircraft_1/rocket_aisheng_d75'
    snapshot = ROOT / 'assets/rocket_aisheng_d75'
    if not snapshot.exists():
        shutil.copytree(source, snapshot)
    original = ET.parse(RUNTIME / 'world.sdf').find("world/model[@name='rocket_aisheng_d75_1']")
    model = copy.deepcopy(original)
    model.set('name', 'g3_aircraft')
    text(model, 'pose', '0 0 5 0 0 0')
    removed = []
    for plugin in list(model.findall('plugin')):
        if plugin.get('name') != 'two_axis::GimbalController':
            removed.append(plugin.attrib.copy())
            model.remove(plugin)
    for uri in model.findall('.//uri'):
        if uri.text and str(source) in uri.text:
            uri.text = uri.text.replace(str(source), str(snapshot))
    for link in model.findall('link'):
        # CJ 接管载机运动；吊舱活动件保留重力和真实关节。
        if link.get('name') not in ('yaw_arm_link', 'camera_link'):
            text(link, 'gravity', 'false')
        for sensor in list(link.findall('sensor')):
            if sensor.get('type') != 'camera':
                link.remove(sensor)
                continue
            # 小型结构验证降低渲染负载；相机位姿和视场不变。
            text(sensor.find('camera/image'), 'width', '640')
            text(sensor.find('camera/image'), 'height', '360')
    gimbal = model.find("plugin[@name='two_axis::GimbalController']")
    for field, value in {
        'command_topic':'/g3/pod/command', 'telemetry_topic':'/g3/pod/telemetry',
        'command_result_topic':'/g3/pod/command_result', 'image_topic':'/g3/pod/image',
        'image_topic_tele':'/g3/pod/image_tele',
        'telemetry_config':str(ASSETS / 'models/gimbals/aisheng-d75/controller/service/telemetry.json'),
    }.items():
        text(gimbal, field, value)
    for node in list(gimbal.findall('sim_truth_target_name')):
        gimbal.remove(node)
    text(gimbal, 'sim_truth_target_name', 'g3_target')
    for sensor in model.findall('.//sensor'):
        text(sensor, 'topic', '/g3/pod/image_tele' if sensor.get('name') == 'camera_tele' else '/g3/pod/image')
    probe = ET.Element('plugin', filename='libcj-g3-probe.so', name='cj_g3::Probe')
    text(probe, 'log', dest / 'states.csv')
    text(probe, 'camera_sensor_name', 'camera')
    model.insert(0, probe)
    sdf = ET.Element('sdf', version='1.10')
    world = ET.SubElement(sdf, 'world', name='cj_g3')
    physics = ET.SubElement(world, 'physics', name='physics', type='ignored')
    text(physics, 'max_step_size', args.step)
    text(physics, 'real_time_factor', 1)
    for filename, name in [('physics','Physics'),('user-commands','UserCommands'),('scene-broadcaster','SceneBroadcaster'),('sensors','Sensors')]:
        plugin = ET.SubElement(world,'plugin',filename=f'gz-sim-{filename}-system',name=f'gz::sim::systems::{name}')
        if name == 'Sensors': text(plugin, 'render_engine', 'ogre2')
    text(world,'gravity','0 0 -9.80665')
    scene = ET.SubElement(world,'scene')
    text(scene,'ambient','.7 .7 .7 1')
    text(scene,'background','.2 .3 .5 1')
    sun = ET.SubElement(world,'light',name='sun',type='directional')
    text(sun,'direction','-.4 .4 -.8')
    text(sun,'diffuse','.9 .9 .9 1')
    world.append(model)
    # 上视零位光轴前方的可投影真值目标；不依赖神经网络。
    target = ET.SubElement(world,'model',name='g3_target')
    text(target,'static','true')
    text(target,'pose','0 0 35 0 0 0')
    link = ET.SubElement(target,'link',name='body')
    visual = ET.SubElement(link,'visual',name='target_visual')
    geo = ET.SubElement(visual,'geometry')
    text(ET.SubElement(geo,'box'),'size','2 2 .5')
    mat=ET.SubElement(visual,'material')
    text(mat,'ambient','1 .1 .1 1'); text(mat,'diffuse','1 .1 .1 1')
    ET.indent(sdf)
    ET.ElementTree(sdf).write(dest/'world.sdf',encoding='utf-8',xml_declaration=True)
    manifest = {'源场景':str(RUNTIME/'world.sdf'), '源模型':original.get('name'),
        '步长秒':args.step,'移除的载机物理插件':removed,
        '保留':'吊舱控制器、真实关节、限位、活动件重力、碰撞和双相机',
        '相机尺寸':[640,360], '状态':'未运行'}
    for repo in [Path('/home/aeroarx/zsh/PX4-Autopilot'), ASSETS]:
        diff = subprocess.check_output(['git','diff','--binary','HEAD'], cwd=repo)
        manifest[str(repo)]={'status':subprocess.check_output(['git','status','--porcelain=v1'],cwd=repo,text=True),
            'tracked_diff_sha256':hashlib.sha256(diff).hexdigest()}
    manifest['world_sha256']=hashlib.sha256((dest/'world.sdf').read_bytes()).hexdigest()
    (dest/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    print(dest)

if __name__ == '__main__':
    main()
