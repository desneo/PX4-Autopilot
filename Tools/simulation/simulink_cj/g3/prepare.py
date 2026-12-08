"""从仓内模型生成独立 G3 raw 夹具；资产仓库仅作为只读输入。"""
from pathlib import Path
import argparse
import copy
import hashlib
import json
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from check_workspace import assert_workspace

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
    if not args.name or Path(args.name).name != args.name or args.name in ('.', '..'):
        parser.error('--name 必须是 runs 下的单层目录名')
    if not 0 < args.step < float('inf'):
        parser.error('--step 必须是大于 0 的有限秒数')
    workspace = assert_workspace()
    assets = workspace['assets']['root']
    dest = ROOT / 'runs' / args.name
    source = ROOT / 'fixture/aircraft.sdf'
    original = ET.parse(source).find('model')
    if original is None:
        raise RuntimeError(f'夹具缺少 model：{source}')
    model = copy.deepcopy(original)
    model.set('name', 'g3_aircraft')
    text(model, 'pose', '0 0 5 0 0 0')
    removed = []
    for plugin in list(model.findall('plugin')):
        if plugin.get('name') != 'two_axis::GimbalController':
            removed.append(plugin.attrib.copy())
            model.remove(plugin)
    mesh_files = {}
    for uri in model.findall('.//mesh/uri'):
        value = (uri.text or '').strip()
        if not value.startswith('model://'):
            raise RuntimeError(f'夹具网格必须使用仓内 model:// URI：{value}')
        relative = value[len('model://'):]
        candidates = [ROOT / 'assets' / relative,
                      assets / 'assembledmodels' / relative,
                      assets / 'models/gimbals' / relative,
                      assets / 'models/vehicles' / relative]
        resolved = next((p.resolve() for p in candidates if p.is_file()), None)
        if resolved is None:
            raise RuntimeError(f'夹具网格无法在当前仓库解析：{value}')
        mesh_files[value] = str(resolved)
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
    if gimbal is None:
        raise RuntimeError('夹具缺少 D75 吊舱控制器')
    gimbal.set('filename', str(ROOT / 'build_gimbal/lib/libgz-aisheng-d75-controller.so'))
    for field, value in {
        'command_topic':'/g3/pod/command', 'telemetry_topic':'/g3/pod/telemetry',
        'command_result_topic':'/g3/pod/command_result', 'image_topic':'/g3/pod/image',
        'image_topic_tele':'/g3/pod/image_tele',
        'telemetry_config':str(assets / 'models/gimbals/aisheng-d75/controller/service/telemetry.json'),
    }.items():
        text(gimbal, field, value)
    for node in list(gimbal.findall('sim_truth_target_name')):
        gimbal.remove(node)
    text(gimbal, 'sim_truth_target_name', 'g3_target')
    for sensor in model.findall('.//sensor'):
        text(sensor, 'topic', '/g3/pod/image_tele' if sensor.get('name') == 'camera_tele' else '/g3/pod/image')
    probe = ET.Element('plugin', filename=str(ROOT / 'build/lib/libcj-g3-probe.so'), name='cj_g3::Probe')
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
    dest.mkdir(parents=True, exist_ok=False)
    ET.indent(sdf)
    ET.ElementTree(sdf).write(dest/'world.sdf',encoding='utf-8',xml_declaration=True)
    manifest = {'源夹具':str(source), '源模型':original.get('name'),
        'fixture_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
        '仓库基线':{key:{**info, 'root':str(info['root'])} for key,info in workspace.items()},
        '本地网格':mesh_files,
        '步长秒':args.step,'移除的载机物理插件':removed,
        '保留':'吊舱控制器、真实关节、限位、活动件重力、碰撞和双相机',
        '相机尺寸':[640,360], '状态':'未运行'}
    for info in workspace.values():
        repo = info['root']
        diff = subprocess.check_output(['git','diff','--binary','HEAD'], cwd=repo)
        manifest[str(repo)]={'status':subprocess.check_output(['git','status','--porcelain=v1'],cwd=repo,text=True),
            'tracked_diff_sha256':hashlib.sha256(diff).hexdigest()}
    manifest['world_sha256']=hashlib.sha256((dest/'world.sdf').read_bytes()).hexdigest()
    (dest/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    print(dest)

if __name__ == '__main__':
    main()
