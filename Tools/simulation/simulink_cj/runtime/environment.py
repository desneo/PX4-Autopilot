"""正式 CJ 环境快照和坐标契约；不导入 Gazebo，不回退到模型内部环境。"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
import math
from pathlib import Path
import struct
from typing import Callable, Mapping, Sequence
import xml.etree.ElementTree as ET


GAS_CONSTANT = 287.05
HEAT_CAPACITY_RATIO = 1.4
ENV_WIRE = struct.Struct('<4IQ3q26d')
ENV_MAGIC = 0x434A4531
ENV_VERSION = 1
ENV_VELOCITY_VALID = 1
# 本机 SDFormat 1.10 world.sdf / atmosphere.sdf 的缺省值，单位明确保留。
SDF_MAGNETIC_ENU_TESLA = (5.5645e-6, 22.8758e-6, -42.3884e-6)
_ZERO14 = (0.0,) * 14


def finite(value, name: str) -> float:
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f'{name} 必须有限')
    return result


def vector(values, count: int = 3, name: str = '向量') -> tuple[float, ...]:
    result = tuple(finite(v, name) for v in values)
    if len(result) != count:
        raise ValueError(f'{name} 必须有 {count} 项')
    return result


def enu_to_ned(values) -> tuple[float, float, float]:
    e, n, u = vector(values)
    return n, e, -u


def ned_to_enu(values) -> tuple[float, float, float]:
    return enu_to_ned(values)


def cross(a, b) -> tuple[float, float, float]:
    a, b = vector(a), vector(b)
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def add(*vectors) -> tuple[float, float, float]:
    checked = [vector(v) for v in vectors]
    return tuple(sum(v[i] for v in checked) for i in range(3))


def quaternion(values) -> tuple[float, float, float, float]:
    q = vector(values, 4, 'wxyz 四元数')
    length = math.hypot(*q)
    if length < 1e-12:
        raise ValueError('四元数长度过小')
    return tuple(v/length for v in q)


def rotate(q, v) -> tuple[float, float, float]:
    """主动旋转：q 表示输入坐标系到输出坐标系的 wxyz 姿态。"""
    w, x, y, z = quaternion(q)
    a, b, c = vector(v)
    return ((1-2*(y*y+z*z))*a + 2*(x*y-w*z)*b + 2*(x*z+w*y)*c,
            2*(x*y+w*z)*a + (1-2*(x*x+z*z))*b + 2*(y*z-w*x)*c,
            2*(x*z-w*y)*a + 2*(y*z+w*x)*b + (1-2*(x*x+y*y))*c)


def inverse_rotate(q, v) -> tuple[float, float, float]:
    w, x, y, z = quaternion(q)
    return rotate((w, -x, -y, -z), v)


@dataclass(frozen=True)
class NavInit:
    """仅启动使用的16 doubles；位置为 CJ CG 的局部NED，速度/角速度为FRD。"""
    position_ned_m: tuple[float, float, float]
    velocity_body_mps: tuple[float, float, float]
    quaternion_wxyz: tuple[float, float, float, float]
    angular_velocity_body_rps: tuple[float, float, float]
    latitude_deg: float
    longitude_deg: float
    altitude_m: float

    def __post_init__(self):
        for name in ('position_ned_m', 'velocity_body_mps', 'angular_velocity_body_rps'):
            object.__setattr__(self, name, vector(getattr(self, name), name=name))
        object.__setattr__(self, 'quaternion_wxyz', quaternion(self.quaternion_wxyz))
        for name in ('latitude_deg', 'longitude_deg', 'altitude_m'):
            object.__setattr__(self, name, finite(getattr(self, name), name))
        if not -90 < self.latitude_deg < 90 or not -180 <= self.longitude_deg <= 180:
            raise ValueError('导航原点经纬度越界；当前不支持极点')

    def flat(self) -> tuple[float, ...]:
        return (*self.position_ned_m, *self.velocity_body_mps, *self.quaternion_wxyz,
                *self.angular_velocity_body_rps, self.latitude_deg, self.longitude_deg, self.altitude_m)

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_mapping(cls, values: Mapping) -> NavInit:
        return cls(**{name: values[name] for name in cls.__dataclass_fields__})


@dataclass(frozen=True)
class EnvBus:
    """C API ABI2 的25 doubles，flat顺序不能随字典顺序改变。

    正式平台terrain15_m[0]为CJ的CG支撑参考面，原始真实地形另记日志；
    ground_reference_environment负责参考点适配，不改变模型Ground逻辑。
    """
    gravity_ned_mps2: tuple[float, float, float]
    wind_ned_mps: tuple[float, float, float]
    temperature_K: float
    pressure_Pa: float
    density_kgpm3: float
    speed_of_sound_mps: float
    terrain15_m: tuple[float, ...]

    def __post_init__(self):
        for name in ('gravity_ned_mps2', 'wind_ned_mps'):
            object.__setattr__(self, name, vector(getattr(self, name), name=name))
        object.__setattr__(self, 'terrain15_m', vector(self.terrain15_m, 15, 'terrain15_m'))
        if math.hypot(*self.gravity_ned_mps2) <= 0:
            raise ValueError('环境重力大小必须为正')
        for name in ('temperature_K', 'pressure_Pa', 'density_kgpm3', 'speed_of_sound_mps'):
            value = finite(getattr(self, name), name)
            if value <= 0:
                raise ValueError(f'{name} 必须为正')
            object.__setattr__(self, name, value)

    def flat(self) -> tuple[float, ...]:
        return (*self.gravity_ned_mps2, *self.wind_ned_mps, self.temperature_K,
                self.pressure_Pa, self.density_kgpm3, self.speed_of_sound_mps, *self.terrain15_m)

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_mapping(cls, values: Mapping) -> EnvBus:
        return cls(**{name: values[name] for name in cls.__dataclass_fields__})


@dataclass(frozen=True)
class Atmosphere:
    temperature_sea_level_K: float = 288.15
    pressure_sea_level_Pa: float = 101325.0
    temperature_gradient_K_per_m: float = -0.0065

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            object.__setattr__(self, name, finite(getattr(self, name), name))
        if self.temperature_sea_level_K <= 0 or self.pressure_sea_level_Pa <= 0:
            raise ValueError('海平面温度及气压必须为正')

    def sample(self, altitude_m: float, gravity_mps2: float) -> tuple[float, float, float, float]:
        """由 dP/dh=-rho*g 和 rho=P/(R*T) 积分；不夹紧高度或隐式回退。"""
        h, g = finite(altitude_m, '海拔'), finite(gravity_mps2, '重力大小')
        if g <= 0:
            raise ValueError('重力大小必须为正')
        t0, p0, lapse = (self.temperature_sea_level_K, self.pressure_sea_level_Pa,
                         self.temperature_gradient_K_per_m)
        temperature = t0 + lapse*h
        if temperature <= 0:
            raise ValueError('当前海拔的大气温度非正')
        try:
            exponent = (-g*h/(GAS_CONSTANT*t0) if lapse == 0 else
                        -g/(GAS_CONSTANT*lapse)*math.log1p(lapse*h/t0))
            pressure = p0*math.exp(exponent)
            density = pressure/(GAS_CONSTANT*temperature)
            sound = math.sqrt(HEAT_CAPACITY_RATIO*GAS_CONSTANT*temperature)
        except (OverflowError, ValueError) as error:
            raise ValueError('大气计算超出有效范围') from error
        result = temperature, pressure, density, sound
        if not all(math.isfinite(v) and v > 0 for v in result):
            raise ValueError('大气计算结果必须为有限正值')
        return result


def world_metadata(world: ET.Element) -> dict:
    """读取运行副本SDF中的静态元数据；明确记录SDFormat缺省，不读取模型常量。"""
    if world.tag != 'world':
        world = world.find('world')
    if world is None:
        raise ValueError('SDF 缺少 world')
    spherical = world.find('spherical_coordinates')
    if spherical is None or spherical.findtext('surface_model', 'EARTH_WGS84') != 'EARTH_WGS84':
        raise ValueError('world 必须提供 EARTH_WGS84 导航参考')
    if spherical.findtext('world_frame_orientation', 'ENU').strip() != 'ENU':
        raise ValueError('当前仅支持 ENU world')
    result = {
        'gravity_enu': vector(world.findtext('gravity', '0 0 -9.8').split()),
        'wind_enu': vector(world.findtext('wind/linear_velocity', '0 0 0').split()),
        'magnetic_enu_tesla': vector(world.findtext('magnetic_field',
            '5.5645e-6 22.8758e-6 -42.3884e-6').split()),
        'temperature_sea_level_K': float(world.findtext('atmosphere/temperature', '288.15')),
        'pressure_sea_level_Pa': float(world.findtext('atmosphere/pressure', '101325')),
        'temperature_gradient_K_per_m': float(world.findtext('atmosphere/temperature_gradient', '-0.0065')),
        'latitude_deg': float(spherical.findtext('latitude_deg', '0')),
        'longitude_deg': float(spherical.findtext('longitude_deg', '0')),
        'elevation_m': float(spherical.findtext('elevation', '0')),
        'heading_deg': float(spherical.findtext('heading_deg', '0')),
    }
    _validate_worldmeta(result)
    return result


def _validate_worldmeta(meta: Mapping):
    if finite(meta['heading_deg'], 'world heading') != 0:
        raise ValueError('当前仅支持 heading_deg=0 的 ENU world，不能忽略非零航向')
    NavInit((0, 0, 0), (0, 0, 0), (1, 0, 0, 0), (0, 0, 0),
            meta['latitude_deg'], meta['longitude_deg'], meta['elevation_m'])


def from_world_snapshot(worldmeta: Mapping, currentCG_ENU: Sequence[float],
                        terrain_query: Callable[[float, float], float] | None = None,
                        *, terrain_position_enu: Sequence[float] | None = None) -> EnvBus:
    """terrain_query返回同一world中ENU地面z；实际网格缓存由调用方持有。

    未提供query时必须显式提供terrain_height_enu_m；绝不假定水平零地面。
    默认在CG下方查询，第0项为裸地面的NED高度，剩余14项为保留0。
    terrain_position_enu只改变地形查询点，大气仍按CG绝对高度计算。
    """
    _validate_worldmeta(worldmeta)
    e, n, u = vector(currentCG_ENU, name='当前CG ENU')
    gravity = enu_to_ned(worldmeta['gravity_enu'])
    wind = enu_to_ned(worldmeta['wind_enu'])
    atmosphere = Atmosphere(*(worldmeta[name] for name in Atmosphere.__dataclass_fields__))
    values = atmosphere.sample(finite(worldmeta['elevation_m'], '原点海拔')+u, math.hypot(*gravity))
    ground_e, ground_n, _ = vector(currentCG_ENU if terrain_position_enu is None else
                                   terrain_position_enu, name='地形查询点ENU')
    ground_u = finite(terrain_query(ground_e, ground_n) if terrain_query is not None else
                      worldmeta['terrain_height_enu_m'], '地面ENU高度')
    return EnvBus(gravity, wind, *values, (-ground_u, *([0.0]*14)))


def _make_trusted_env_bus(gravity_ned: tuple[float, float, float],
                          wind_ned: tuple[float, float, float],
                          temperature_K: float, pressure_Pa: float,
                          density_kgpm3: float, speed_of_sound_mps: float,
                          terrain0_m: float) -> EnvBus:
    bus = object.__new__(EnvBus)
    object.__setattr__(bus, 'gravity_ned_mps2', gravity_ned)
    object.__setattr__(bus, 'wind_ned_mps', wind_ned)
    object.__setattr__(bus, 'temperature_K', temperature_K)
    object.__setattr__(bus, 'pressure_Pa', pressure_Pa)
    object.__setattr__(bus, 'density_kgpm3', density_kgpm3)
    object.__setattr__(bus, 'speed_of_sound_mps', speed_of_sound_mps)
    object.__setattr__(bus, 'terrain15_m', (terrain0_m, *_ZERO14))
    return bus


def ground_reference_environment(worldmeta: Mapping, cg_enu: Sequence[float],
                                 quaternion_body_to_ned_wxyz: Sequence[float],
                                 support_offset_body_frd_m: Sequence[float],
                                 terrain_query: Callable[[float, float], float]) -> tuple[EnvBus, dict]:
    """将真实地面换算成旧CJ Ground所需的CG支撑参考面。

    support_offset为固定名义支撑点相对CG的FRD杆臂，不是本次出生高度。
    只在支撑点ENU水平位置查询一次真实网格；不模拟完整坡面/刚体接触。
    """
    cg_e, cg_n, cg_u = vector(cg_enu, name='CG ENU')
    ox, oy, oz = vector(support_offset_body_frd_m, name='名义支撑点FRD杆臂')
    qw, qx, qy, qz = quaternion(quaternion_body_to_ned_wxyz)
    ond_n = (1. - 2. * (qy * qy + qz * qz)) * ox + 2. * (qx * qy - qw * qz) * oy + 2. * (qx * qz + qw * qy) * oz
    ond_e = 2. * (qx * qy + qw * qz) * ox + (1. - 2. * (qx * qx + qz * qz)) * oy + 2. * (qy * qz - qw * qx) * oz
    ond_d = 2. * (qx * qz - qw * qy) * ox + 2. * (qy * qz + qw * qx) * oy + (1. - 2. * (qx * qx + qy * qy)) * oz
    support_enu = (cg_e + ond_e, cg_n + ond_n, cg_u - ond_d)
    if terrain_query is None:
        raw = from_world_snapshot(worldmeta, (cg_e, cg_n, cg_u), None, terrain_position_enu=support_enu)
        raw_ned = raw.terrain15_m[0]
        effective = finite(raw_ned - ond_d, 'CJ有效CG支撑面NED')
        environment = replace(raw, terrain15_m=(effective, *raw.terrain15_m[1:]))
    else:
        heading = finite(worldmeta['heading_deg'], 'world heading')
        lat = finite(worldmeta['latitude_deg'], 'latitude_deg')
        lon = finite(worldmeta['longitude_deg'], 'longitude_deg')
        elev = finite(worldmeta['elevation_m'], '原点海拔')
        if heading != 0. or not (-90. < lat < 90. and -180. <= lon <= 180.):
            _validate_worldmeta(worldmeta)
        ge, gn, gu = vector(worldmeta['gravity_enu'])
        we, wn, wu = vector(worldmeta['wind_enu'])
        g_mag = math.hypot(gn, ge, -gu)
        if g_mag <= 0.:
            raise ValueError('环境重力大小必须为正')
        t0 = finite(worldmeta['temperature_sea_level_K'], 'temperature_sea_level_K')
        p0 = finite(worldmeta['pressure_sea_level_Pa'], 'pressure_sea_level_Pa')
        lapse = finite(worldmeta['temperature_gradient_K_per_m'], 'temperature_gradient_K_per_m')
        if t0 <= 0. or p0 <= 0.:
            raise ValueError('海平面温度及气压必须为正')
        h = elev + cg_u
        temperature = t0 + lapse * h
        if temperature <= 0.:
            raise ValueError('当前海拔的大气温度非正')
        try:
            exponent = (-g_mag * h / (GAS_CONSTANT * t0) if lapse == 0. else
                        -g_mag / (GAS_CONSTANT * lapse) * math.log1p(lapse * h / t0))
            pressure = p0 * math.exp(exponent)
            density = pressure / (GAS_CONSTANT * temperature)
            sound = math.sqrt(HEAT_CAPACITY_RATIO * GAS_CONSTANT * temperature)
        except (OverflowError, ValueError) as error:
            raise ValueError('大气计算超出有效范围') from error
        if not (math.isfinite(temperature) and temperature > 0. and
                math.isfinite(pressure) and pressure > 0. and
                math.isfinite(density) and density > 0. and
                math.isfinite(sound) and sound > 0.):
            raise ValueError('大气计算结果必须为有限正值')
        ground_u = finite(terrain_query(support_enu[0], support_enu[1]), '地面ENU高度')
        raw_ned = -ground_u
        effective = finite(raw_ned - ond_d, 'CJ有效CG支撑面NED')
        environment = _make_trusted_env_bus(
            (gn, ge, -gu), (wn, we, -wu), temperature, pressure, density, sound, effective)
    reference = {
        'support_enu_m': support_enu,
        'raw_terrain_enu_m': -raw_ned,
        'raw_terrain_ned_m': raw_ned,
        'effective_cg_plane_ned_m': effective,
        'support_offset_body_frd_m': (ox, oy, oz),
    }
    return environment, reference


@dataclass(frozen=True)
class EnvironmentFrame:
    seq: int
    start_ns: int
    end_ns: int
    environment_time_ns: int
    base_position_enu: tuple[float, ...]
    base_quaternion_wxyz: tuple[float, ...]
    base_linear_velocity_enu: tuple[float, ...]
    base_angular_velocity_enu: tuple[float, ...]
    worldmeta: dict


def decode_environment_frame(payload: bytes) -> EnvironmentFrame:
    """与 cj_gazebo_environment.h 的 env_v1 256字节布局逐项对应。"""
    if len(payload) != ENV_WIRE.size:
        raise ValueError('env_v1 请求必须恰好为256字节')
    unpacked = ENV_WIRE.unpack(payload)
    magic, version, size, flags, seq, start, end, stamp = unpacked[:8]
    if (magic, version, size, flags) != (ENV_MAGIC, ENV_VERSION, ENV_WIRE.size, ENV_VELOCITY_VALID):
        raise ValueError('env_v1 头、版本或速度有效标志错误')
    if seq <= 0 or start < 0 or end <= start or stamp != start:
        raise ValueError('env_v1 序号或起止/环境时间错误')
    values = unpacked[8:]
    if not all(map(math.isfinite, values)):
        raise ValueError('env_v1 数据 必须有限')
    q = values[3:7]
    if abs(math.hypot(*q) - 1.) > 1e-6:
        raise ValueError('env_v1 基座四元数未归一化')
    t0, p0, lapse, lat, lon, elev, heading = values[19:26]
    if heading != 0.:
        raise ValueError('当前仅支持 heading_deg=0 的 ENU world，不能忽略非零航向')
    if not (-90. < lat < 90. and -180. <= lon <= 180.):
        raise ValueError('导航原点经纬度越界；当前不支持极点')
    if t0 <= 0. or p0 <= 0.:
        raise ValueError('海平面温度及气压必须为正')
    gravity_enu = values[13:16]
    if math.hypot(*gravity_enu) <= 0.:
        raise ValueError('env_v1 重力大小必须为正')
    meta = {
        'temperature_sea_level_K': t0,
        'pressure_sea_level_Pa': p0,
        'temperature_gradient_K_per_m': lapse,
        'latitude_deg': lat,
        'longitude_deg': lon,
        'elevation_m': elev,
        'heading_deg': heading,
        'gravity_enu': gravity_enu,
        'wind_enu': values[16:19],
    }
    return EnvironmentFrame(seq, start, end, stamp, values[:3], q, values[7:10], values[10:13], meta)


def ned_to_geodetic(position_ned_m, latitude_deg: float, longitude_deg: float,
                    altitude_m: float) -> tuple[float, float, float]:
    """局部WGS84切平面NED→ECEF→LLA；导航原点海拔视为同一MSL/椭球基准。

    当前没有大地水准面模型，不能虚构MSL与椭球高之间的改正。
    """
    n, e, d = vector(position_ned_m)
    lat, lon, alt = finite(latitude_deg, '纬度'), finite(longitude_deg, '经度'), finite(altitude_m, '海拔')
    if not -90 < lat < 90 or not -180 <= lon <= 180:
        raise ValueError('导航原点经纬度越界')
    a, e2 = 6378137.0, 6.6943799901413165e-3
    phi, lam = math.radians(lat), math.radians(lon)
    sp, cp, sl, cl = math.sin(phi), math.cos(phi), math.sin(lam), math.cos(lam)
    radius = a/math.sqrt(1-e2*sp*sp)
    x = (radius+alt)*cp*cl - sp*cl*n - sl*e - cp*cl*d
    y = (radius+alt)*cp*sl - sp*sl*n + cl*e - cp*sl*d
    z = (radius*(1-e2)+alt)*sp + cp*n - sp*d
    rho = math.hypot(x, y)
    if rho < 1e-6:
        raise ValueError('位置接近地轴，超出局部导航接口范围')
    out_phi = math.atan2(z, rho*(1-e2))
    for _ in range(12):
        radius = a/math.sqrt(1-e2*math.sin(out_phi)**2)
        next_phi = math.atan2(z+e2*radius*math.sin(out_phi), rho)
        if abs(next_phi-out_phi) < 1e-15:
            out_phi = next_phi
            break
        out_phi = next_phi
    radius = a/math.sqrt(1-e2*math.sin(out_phi)**2)
    return math.degrees(out_phi), math.degrees(math.atan2(y, x)), rho/math.cos(out_phi)-radius


# 解析部分从本仓 scenarios/02_rocket_two_axis_pod/prepare_world.py 的
# terrain_surfaces 保留相同限制；仅将逐点查询改为一次加载后的三角面缓存。
def _numbers(text, count=None):
    values = [finite(item, 'DAE数值') for item in (text or '').split()]
    if count is not None and len(values) != count:
        raise ValueError(f'DAE数值必须为{count}项')
    return values

def _load_terrain_triangles(world: ET.Element) -> list:
    """沿用场景02 terrain_surfaces 的DAE校验、平移及三角面解释。"""
    tiles = [model for model in world.findall("model") if model.get("name", "").startswith("tile_")]
    if not tiles:
        if world.findall(".//collision"):
            raise ValueError("world含物理碰撞体但缺少支持的tile_*地形，不能假定地面为0")
        return []  # 只允许完全无碰撞体的独立fixture使用原点水平面。
    result = []
    for model in tiles:
        if model.findtext("static", "false").strip().lower() not in {"true", "1"}:
            raise ValueError("出生点地形必须为静态tile模型")
        link = model.find("link[@name='terrain']")
        collision = link.find("collision[@name='ground']") if link is not None else None
        mesh = collision.find("geometry/mesh") if collision is not None else None
        if mesh is None:
            raise ValueError(f"地形缺少terrain::ground mesh：{model.get('name')}")
        translation = [0.0, 0.0, 0.0]
        for frame in (model, link, collision):
            pose = frame.find("pose")
            if pose is not None and pose.get("relative_to"):
                raise ValueError("当前地形不支持relative_to坐标系")
            values = _numbers(frame.findtext("pose", "0 0 0 0 0 0"), 6)
            if any(value != 0 for value in values[3:]):
                raise ValueError("当前地形只支持平移的tile/link/collision姿态")
            translation = [a+b for a, b in zip(translation, values[:3])]
        path = Path((mesh.findtext("uri") or "").removeprefix("file://"))
        if not path.is_absolute() or not path.is_file() or path.suffix.lower() != ".dae":
            raise ValueError(f"地形必须是存在的绝对路径DAE：{path}")
        if mesh.find("submesh") is not None or _numbers(mesh.findtext("scale", "1 1 1"), 3) != [1, 1, 1]:
            raise ValueError("当前地形不支持submesh或非单位mesh scale")
        try:
            root = ET.parse(path).getroot()
        except ET.ParseError as error:
            raise ValueError(f"无法解析地形DAE：{path}") from error
        for item in root.iter():
            item.tag = item.tag.rsplit("}", 1)[-1]
        unit = root.find("asset/unit")
        if root.findtext("asset/up_axis") != "Z_UP" or unit is None or _numbers(unit.get("meter"), 1) != [1]:
            raise ValueError("当前地形仅支持米制Z_UP DAE")
        geometries = root.findall("library_geometries/geometry")
        nodes = root.findall("library_visual_scenes/visual_scene/node")
        scene_ref = root.find("scene/instance_visual_scene")
        scene = root.find("library_visual_scenes/visual_scene")
        if (len(geometries) != 1 or len(nodes) != 1 or scene_ref is None or scene is None
                or scene_ref.get("url") != "#"+scene.get("id", "")
                or any(item.tag != "instance_geometry" for item in nodes[0])
                or len(nodes[0]) != 1 or nodes[0][0].get("url") != "#"+geometries[0].get("id", "")):
            raise ValueError("当前地形仅支持单geometry、单平铺identity实例的DAE")
        data = geometries[0].find("mesh")
        triangles = data.findall("triangles") if data is not None else []
        if data is None or not triangles or any(item.tag not in {"source", "vertices", "triangles"} for item in data):
            raise ValueError("当前地形仅支持DAE triangles")
        for primitive in triangles:
            inputs = primitive.findall("input")
            vertex = next((item for item in inputs if item.get("semantic") == "VERTEX"), None)
            if vertex is None:
                raise ValueError("地形三角面缺少VERTEX")
            vertices = data.find(f"vertices[@id='{vertex.get('source', '').lstrip('#')}']")
            position = vertices.find("input[@semantic='POSITION']") if vertices is not None else None
            source = data.find(f"source[@id='{position.get('source', '').lstrip('#')}']") if position is not None else None
            array = source.find("float_array") if source is not None else None
            accessor = source.find("technique_common/accessor") if source is not None else None
            if array is None or accessor is None or accessor.get("source") != "#"+array.get("id", ""):
                raise ValueError("地形POSITION源无效")
            values = _numbers(array.text)
            count, stride, offset = (int(accessor.get(k, default)) for k, default in (("count", "0"), ("stride", "1"), ("offset", "0")))
            if count <= 0 or stride != 3 or offset != 0 or len(values) != count*3 or int(array.get("count", "0")) != len(values):
                raise ValueError("地形POSITION数量或stride无效")
            coordinates = [tuple(values[i+j]+translation[j] for j in range(3)) for i in range(0, len(values), 3)]
            input_stride = max(int(item.get("offset", "0")) for item in inputs)+1
            vertex_offset = int(vertex.get("offset", "0"))
            indices = [int(value) for value in (primitive.findtext("p") or "").split()]
            if (input_stride <= 0 or vertex_offset < 0 or int(primitive.get("count", "0")) <= 0
                    or len(indices) != int(primitive.get("count", "0"))*3*input_stride):
                raise ValueError("地形三角面索引数量无效")
            indices = indices[vertex_offset::input_stride]
            if any(index < 0 or index >= len(coordinates) for index in indices):
                raise ValueError("地形三角面顶点索引越界")
            for i in range(0, len(indices), 3):
                a, b, c = (coordinates[index] for index in indices[i:i+3])
                denominator = (b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1])
                if abs(denominator) < 1e-12:
                    raise ValueError("地形三角面在XY平面退化")
                ab, ac = ([b[k]-a[k] for k in range(3)], [c[k]-a[k] for k in range(3)])
                normal = (ab[1]*ac[2]-ab[2]*ac[1], ab[2]*ac[0]-ab[0]*ac[2], denominator)
                length = math.sqrt(sum(value*value for value in normal))
                normal = tuple(value/length*(1 if denominator > 0 else -1) for value in normal)
                result.append((a, b, c, denominator, normal))
    return result


class TerrainCache:
    """只解析一次正式网格；空间格只筛候选，最终高度始终由真实三角面重心插值。"""
    CELL_SIZE_M = 64.0

    def __init__(self, world: ET.Element):
        self.triangles = _load_terrain_triangles(world)
        self.buckets = {}
        self._neighbor_cache = {}
        for index, (a, b, c, denominator, normal) in enumerate(self.triangles):
            lo_x, hi_x = min(a[0], b[0], c[0]), max(a[0], b[0], c[0])
            lo_y, hi_y = min(a[1], b[1], c[1]), max(a[1], b[1], c[1])
            for ix in range(math.floor(lo_x/self.CELL_SIZE_M), math.floor(hi_x/self.CELL_SIZE_M)+1):
                for iy in range(math.floor(lo_y/self.CELL_SIZE_M), math.floor(hi_y/self.CELL_SIZE_M)+1):
                    self.buckets.setdefault((ix, iy), []).append(index)

    @classmethod
    def from_world(cls, world_path) -> TerrainCache:
        path = Path(world_path).resolve()
        world = ET.parse(path).getroot()
        if world.tag != 'world':
            world = world.find('world')
        if world is None:
            raise ValueError('地形SDF缺少world')
        # 基础world常为相对mesh路径，正式运行副本已为绝对路径；两者都先固定到同一文件。
        for model in world.findall('model'):
            if model.get('name', '').startswith('tile_'):
                for uri in model.findall('.//collision/geometry/mesh/uri'):
                    raw = (uri.text or '').removeprefix('file://')
                    if not Path(raw).is_absolute():
                        uri.text = str((path.parent/raw).resolve())
        return cls(world)

    def surface(self, e: float, n: float) -> tuple[float, tuple[float, float, float]]:
        x, y = finite(e, '地形E'), finite(n, '地形N')
        if not self.triangles:
            return 0.0, (0.0, 0.0, 1.0)
        key = math.floor(x/self.CELL_SIZE_M), math.floor(y/self.CELL_SIZE_M)
        height, normal = None, None
        # 同原函数保留共边容差；格边同时查看相邻格，不能在浮点边缘漏掉三角面。
        candidates = self._neighbor_cache.get(key)
        if candidates is None:
            indices = set()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    indices.update(self.buckets.get((key[0]+dx, key[1]+dy), ()))
            candidates = tuple(self.triangles[i] for i in sorted(indices))
            self._neighbor_cache[key] = candidates
        for a, b, c, denominator, candidate_normal in candidates:
            u = ((b[1]-c[1])*(x-c[0])+(c[0]-b[0])*(y-c[1]))/denominator
            v = ((c[1]-a[1])*(x-c[0])+(a[0]-c[0])*(y-c[1]))/denominator
            if min(u, v, 1-u-v) >= -1e-10:
                candidate = u*a[2]+v*b[2]+(1-u-v)*c[2]
                if height is None or candidate > height+1e-9:
                    height, normal = candidate, candidate_normal
        if height is None:
            raise ValueError('当前位置不在已验证地形三角面覆盖范围内')
        return float(height), normal

    def height(self, e: float, n: float) -> float:
        return self.surface(e, n)[0]
