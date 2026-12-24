"""只后处理场景生成的运行副本；不修改基础资产或默认场景生成器。"""
from __future__ import annotations
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from check_workspace import assert_workspace

MOTOR = 'gz::sim::systems::MulticopterMotorModel'
AERO = 'gz::sim::systems::AdvancedLiftDrag'
CONTROLLERS = {'two_axis::GimbalController', 'aisheng_d65::GimbalController',
               'hf_2603::GimbalController',
               'zhongke_d80::GimbalController', 'jielian_a2416a::StrapdownController'}


def numbers(text, count):
    values = [float(x) for x in text.split()]
    if len(values) != count or not all(math.isfinite(x) for x in values):
        raise ValueError(f'需要 {count} 个有限数值：{text}')
    return values


def set_text(parent, tag, value):
    node = parent.find(tag)
    if node is None:
        node = ET.SubElement(parent, tag)
    node.text = str(value)
    return node


def multiply(a, b):
    w, x, y, z = a
    u, v, s, t = b
    return [w*u-x*v-y*s-z*t, w*v+x*u+y*t-z*s,
            w*s-x*t+y*u+z*v, w*t+x*s-y*v+z*u]


def rotate(q, v):
    return multiply(multiply(q, [0, *v]), [q[0], -q[1], -q[2], -q[3]])[1:]


def pose(node):
    element = node.find('pose')
    if element is not None and element.get('relative_to'):
        raise ValueError('运行初始化尚不接受含relative_to的model/link/sensor位姿')
    values = numbers(node.findtext('pose', '0 0 0 0 0 0'), 6)
    r, p, y = [v / 2 for v in values[3:]]
    q = multiply(multiply([math.cos(y), 0, 0, math.sin(y)],
                          [math.cos(p), 0, math.sin(p), 0]),
                 [math.cos(r), math.sin(r), 0, 0])
    return values[:3], q


def compose(first, second):
    p, q = first
    r, s = second
    return [a + b for a, b in zip(p, rotate(q, r))], multiply(q, s)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def world_metadata(world, source):
    spherical = world.find('spherical_coordinates')
    if spherical is None or spherical.findtext('surface_model', 'EARTH_WGS84') != 'EARTH_WGS84' \
            or spherical.findtext('world_frame_orientation', 'ENU') != 'ENU':
        raise ValueError('CJ正式world必须明确提供WGS84/ENU spherical_coordinates')
    geo = {key: float(spherical.findtext(tag, default)) for key, tag, default in [
        ('latitude_deg', 'latitude_deg', 'nan'), ('longitude_deg', 'longitude_deg', 'nan'),
        ('elevation_m', 'elevation', 'nan'), ('heading_deg', 'heading_deg', '0')]}
    if not all(math.isfinite(v) for v in geo.values()) or abs(geo['latitude_deg']) > 90 \
            or abs(geo['longitude_deg']) > 180 or abs(geo['heading_deg']) > 1e-12:
        raise ValueError('CJ地理原点非法或heading非零；禁止用旋转导航系代替初始姿态')
    atmosphere = world.find('atmosphere')
    if atmosphere is not None and atmosphere.get('type', 'adiabatic') != 'adiabatic':
        raise ValueError('当前环境适配仅支持adiabatic大气')
    # 与已安装SDFormat14的1.10 atmosphere.sdf默认值相同，明确标识为海平面值。
    atmo = {}
    for key, tag, default in [('temperature_sea_level_K', 'temperature', '288.15'),
                              ('pressure_sea_level_Pa', 'pressure', '101325'),
                              ('temperature_gradient_K_per_m', 'temperature_gradient', '-0.0065')]:
        value = float(atmosphere.findtext(tag, default) if atmosphere is not None else default)
        if not math.isfinite(value) or (tag != 'temperature_gradient' and value <= 0):
            raise ValueError('大气配置必须为有限且有效数值')
        atmo[key] = value
    return {'schema_version': 1, 'world_name': world.get('name'), **geo, **atmo,
            'gravity_enu': numbers(world.findtext('gravity', '0 0 -9.8'), 3),
            'wind_enu': numbers(world.findtext('wind/linear_velocity', '0 0 0'), 3),
            'magnetic_enu_tesla': numbers(world.findtext('magnetic_field',
                                                       '5.5645e-6 22.8758e-6 -42.3884e-6'), 3),
            'atmosphere_reference': 'sea_level',
            'terrain_source_world': str(source), 'terrain_source_sha256': sha(source),
            'defaults_source': 'SDFormat14/1.10 world.sdf及atmosphere.sdf'}


def sensor_reference(base, kind, cg):
    sensors = [s for s in base.findall('sensor') if s.get('type') == kind]
    if len(sensors) != 1:
        raise ValueError(f'base必须保留唯一{kind}传感器')
    p, q = pose(sensors[0])
    return {'name': sensors[0].get('name'), 'position_base_flu': p, 'rotation_base_wxyz': q,
            'position_cg_frd': [(p[i] - cg[i]) * sign for i, sign in enumerate((1, -1, -1))]}


def prepare_runtime_world(source_world, output_world, aircraft, *, engine_path, driver_path,
                          environment_plugin_path, step_s=.001, metadata_path=None, assets_root=None,
                          parallel_requests=True):
    workspace = assert_workspace(assets_root=assets_root)
    source, output = Path(source_world).resolve(), Path(output_world).resolve()
    metadata_path = Path(metadata_path).resolve() if metadata_path else output.with_name('world_metadata.json')
    assets = workspace['assets']['root']
    if source == output or output == metadata_path or output.exists() or metadata_path.exists():
        raise ValueError('运行world/元数据必须使用新的独立输出文件，不能覆盖输入或证据')
    if any(p.is_relative_to(assets) for p in (output, metadata_path)):
        raise ValueError('禁止把CJ后处理结果写入资产仓')
    if step_s not in (.001, .004):
        raise ValueError('当前CJ运行world步长仅支持已验证的0.001/0.004秒')
    if not isinstance(parallel_requests, bool):
        raise ValueError('parallel_requests 必须为布尔值')
    libraries = [Path(p).resolve() for p in (engine_path, driver_path, environment_plugin_path)]
    if not all(p.is_file() for p in libraries):
        raise ValueError('必须先构建私有engine、driver与environment插件')
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    if world is None or not world.get('name'):
        raise ValueError('输入必须为已生成且有名称的world副本')
    context = world_metadata(world, source)
    items = list(aircraft)
    if not items or len({a['id'] for a in items}) != len(items) or len({a['model'] for a in items}) != len(items):
        raise ValueError('受控飞机不能为空，ID/模型名必须唯一')
    physical = world.findall("plugin[@name='gz::sim::systems::Physics']")
    if len(physical) != 1 or world.find('physics') is None:
        raise ValueError('world必须保留唯一Physics系统与physics配置')
    for old in list(physical[0].findall('engine')):
        physical[0].remove(old)
    ET.SubElement(physical[0], 'engine', filename=str(libraries[0]))
    physics = world.find('physics')
    set_text(physics, 'max_step_size', step_s)
    raw_rtf = float(physics.findtext('real_time_factor', '1'))
    if not math.isfinite(raw_rtf) or raw_rtf < 0:
        raise ValueError('physics/real_time_factor 必须为非负有限数')
    if world.findall("plugin[@name='cj_runtime::GazeboEnvironment']"):
        raise ValueError('输入已含CJ环境插件，拒绝重复后处理')
    ET.SubElement(world, 'plugin', filename=str(libraries[2]), name='cj_runtime::GazeboEnvironment')
    if world.findall("plugin[@name='cj_kinematic::Coordinator']"):
        raise ValueError('输入已含CJ并行协调器，拒绝重复后处理')
    if parallel_requests:
        coordinator = ET.SubElement(world, 'plugin', filename=str(libraries[1]), name='cj_kinematic::Coordinator')
        set_text(coordinator, 'expected_models', len(items))
        set_text(coordinator, 'step_size', step_s)
        set_text(coordinator, 'real_time_factor', raw_rtf)
        set_text(coordinator, 'max_catchup_s', 0.05)
        if raw_rtf > 0:
            set_text(physics, 'real_time_factor', 0)
    models = []
    for item in items:
        name, ident = item['model'], item['id']
        candidates = [m for m in world.findall('model') if m.get('name') == name]
        if len(candidates) != 1:
            raise ValueError(f'world缺少唯一受控飞机：{name}')
        model = candidates[0]
        if model.findtext('static', 'false').lower() in ('true', '1'):
            raise ValueError('CJ受控飞机仍须是动态装配，不得global static')
        motors = model.findall(f"plugin[@name='{MOTOR}']")
        aero = model.findall(f"plugin[@name='{AERO}']")
        if len(motors) != 4 or sorted(int(p.findtext('motorNumber', '-1')) for p in motors) != list(range(4)) or len(aero) != 1:
            raise ValueError(f'{name}必须含原生4路唯一motor及1个aero，不能静默接受残缺动力学')
        controls = [p for p in model.findall('plugin') if p.get('name') in CONTROLLERS]
        if len(controls) != 1:
            raise ValueError(f'{name}缺少唯一受保护吊舱controller')
        if model.findall("plugin[@name='cj_kinematic::Driver']"):
            raise ValueError('模型已经包含CJ驱动')
        before = {tag: [ET.tostring(n) for n in model.findall('.//' + tag)] for tag in ('joint', 'sensor', 'collision')}
        controller_before = ET.tostring(controls[0])
        generated = Path(item['generated_model_dir']).resolve()
        parameters_path = generated / 'parameters.json'
        parameters = json.loads(parameters_path.read_text())
        assembly = parameters.get('assembly', {})
        reference = assembly.get('px4_reference') or parameters.get('px4_reference')
        if not reference or reference.get('reference_pose') != 'zero_joint_positions':
            raise ValueError('必须从该实例生成参数读取固定零关节名义CG，不使用D75默认值')
        cg = numbers(' '.join(map(str, reference['assembly_nominal_cg_flu_m'])), 3)
        base_name = item.get('root_link', 'base_link')
        base = model.find(f"link[@name='{base_name}']")
        if base is None:
            raise ValueError('受控模型缺少base link')
        bp, bq = compose(pose(model), pose(base))
        fixed = controls[0].get('name') == 'jielian_a2416a::StrapdownController'
        camera = controls[0].findtext('camera_link', 'seeker_link' if fixed else 'camera_link')
        mount = controls[0].findtext('mount_link', camera if fixed else 'mount_link')
        sensor = controls[0].findtext('camera_sensor', 'camera')
        for plugin in motors + aero:
            model.remove(plugin)
        driver = ET.SubElement(model, 'plugin', filename=str(libraries[1]), name='cj_kinematic::Driver')
        driver_paths = {key: Path(item.get(key, output.parent / f'{key}_{ident}{suffix}')).resolve()
                        for key, suffix in [('log', '.csv'), ('observer', '.json'), ('schema', '.json')]}
        values = {'source_socket': str(Path(item['source_socket']).resolve()), 'source_protocol': 'env_v1',
                  'parallel_requests': str(parallel_requests).lower(),
                  'step_size': step_s, 'disturbance': 'false', 'base_link': base_name,
                  'mount_link': mount, 'camera_link': camera, 'camera_sensor_name': sensor,
                  'position_offset': '0 0 0', **driver_paths}
        if fixed:
            values.update(yaw_joint='', pitch_joint='')
        for key, value in values.items():
            set_text(driver, key, value)
        if controller_before != ET.tostring(controls[0]) or before != {
                tag: [ET.tostring(n) for n in model.findall('.//' + tag)] for tag in before}:
            raise ValueError('CJ后处理不允许改动吊舱、关节、sensor或碰撞定义')
        models.append({'id': ident, 'model': name, 'generated_model_dir': str(generated),
                       'base_pose_enu': {'position': bp, 'quaternion_wxyz': bq},
                       'initial_linear_velocity_enu': [0., 0., 0.], 'initial_angular_velocity_enu': [0., 0., 0.],
                       'cg_model_flu_m': cg, 'imu': sensor_reference(base, 'imu', cg),
                       'gps': sensor_reference(base, 'navsat', cg), 'generated_reference': reference,
                       'parameters_sha256': sha(parameters_path), 'source_socket': values['source_socket'],
                       'driver_paths': {k: str(v) for k, v in driver_paths.items()},
                       'removed_plugins': [MOTOR] * 4 + [AERO], 'fixed': fixed})
    metadata = {'schema_version': 1, 'source_world': str(source), 'world': str(output),
                'world_meta': context, 'models': models, 'step_s': step_s,
                'source_protocol': 'env_v1', 'request_bytes': 256, 'parallel_requests': parallel_requests,
                'private_libraries': {key: {'path': str(path), 'sha256': sha(path)} for key, path in
                                      zip(('engine', 'driver', 'environment'), libraries)}}
    output.parent.mkdir(parents=True, exist_ok=True)
    metadata_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space='  ')
    tree.write(output, encoding='utf-8', xml_declaration=True)
    metadata['world_sha256'] = sha(output)
    metadata_path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    return metadata


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('source-world', 'output', 'aircraft-config', 'engine', 'driver', 'environment-plugin'):
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--step', type=float, default=.001)
    parser.add_argument('--metadata', type=Path)
    args = parser.parse_args()
    prepare_runtime_world(args.source_world, args.output, json.loads(args.aircraft_config.read_text()),
                          engine_path=args.engine, driver_path=args.driver,
                          environment_plugin_path=args.environment_plugin, step_s=args.step,
                          metadata_path=args.metadata)


if __name__ == '__main__':
    main()
