"""环境接口、静力大气与正式三角面缓存的必要回归。"""
import copy
import importlib.util
import math
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

RUNTIME = Path(__file__).resolve().parents[1]
PX4 = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(RUNTIME))
import environment as env


def metadata():
    return dict(gravity_enu=(0, 0, -9.80665), wind_enu=(2, 3, 4),
                temperature_sea_level_K=288.15, pressure_sea_level_Pa=101325,
                temperature_gradient_K_per_m=-0.0065, latitude_deg=32,
                longitude_deg=119, elevation_m=20, heading_deg=0,
                terrain_height_enu_m=2)


class EnvironmentTest(unittest.TestCase):
    def test_layout_roundtrip(self):
        nav = env.NavInit((1, 2, 3), (4, 5, 6), (1, 0, 0, 0), (7, 8, 9), 32, 119, 20)
        self.assertEqual(len(nav.flat()), 16)
        self.assertEqual(env.NavInit.from_mapping(nav.to_dict()), nav)
        bus = env.from_world_snapshot(metadata(), (5, 6, 10))
        self.assertEqual(len(bus.flat()), 25)
        self.assertEqual(env.EnvBus.from_mapping(bus.to_dict()), bus)
        self.assertEqual(bus.gravity_ned_mps2, (0, 0, 9.80665))
        self.assertEqual(bus.wind_ned_mps, (3, 2, -4))
        self.assertEqual(bus.terrain15_m, (-2, *([0.0]*14)))

    def test_atmosphere_hydrostatic(self):
        atmosphere = env.Atmosphere()
        t, p, rho, sound = atmosphere.sample(1000, 9.80665)
        expected = 101325*(t/288.15)**(-9.80665/(287.05*-0.0065))
        self.assertAlmostEqual(t, 281.65)
        self.assertAlmostEqual(p, expected, places=8)
        self.assertAlmostEqual(rho, p/(287.05*t), places=13)
        self.assertAlmostEqual(sound, math.sqrt(1.4*287.05*t), places=12)
        # 数值求导核对物理方程，避免只镜像实现。
        delta = .01
        derivative = (atmosphere.sample(1000+delta, 9.80665)[1]-
                      atmosphere.sample(1000-delta, 9.80665)[1])/(2*delta)
        self.assertAlmostEqual(derivative, -rho*9.80665, places=7)

    def test_atmosphere_isothermal_and_near_zero_lapse(self):
        result = env.Atmosphere(300, 100000, 0).sample(500, 10)
        self.assertAlmostEqual(result[1], 100000*math.exp(-10*500/(287.05*300)))
        near = env.Atmosphere(300, 100000, 1e-14).sample(500, 10)
        self.assertAlmostEqual(near[1], result[1], places=6)

    def test_no_environment_fallback(self):
        for mutation in (dict(gravity_enu=(0, 0, 0)), dict(pressure_sea_level_Pa=-1),
                         dict(temperature_sea_level_K=float('nan')), dict(heading_deg=10)):
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                env.from_world_snapshot(metadata() | mutation, (0, 0, 0))
        meta = metadata()
        del meta['terrain_height_enu_m']
        with self.assertRaises(KeyError):
            env.from_world_snapshot(meta, (0, 0, 0))
        with self.assertRaises(ValueError):
            env.Atmosphere().sample(100000, 9.8)
        with self.assertRaises(ValueError):
            env.NavInit((0, 0, 0), (0, 0, 0), (0, 0, 0, 0), (0, 0, 0), 32, 119, 0)

    def test_snapshot_queries_current_position_and_absolute_altitude(self):
        calls = []
        def ground(e, n):
            calls.append((e, n))
            return e+2*n
        bus = env.from_world_snapshot(metadata(), (5, 6, 10), ground)
        self.assertEqual(calls, [(5, 6)])
        self.assertEqual(bus.terrain15_m[0], -17)
        self.assertEqual(bus.temperature_K, 288.15-.0065*30)

    def test_nominal_ground_reference_preserves_base_spawn_clearance(self):
        spawn_z, cg_model_z = .215, .0444
        cg = (0, 0, spawn_z+cg_model_z)
        calls = []
        def ground(e, n):
            calls.append((e, n))
            return 0.0
        bus, reference = env.ground_reference_environment(
            metadata(), cg, (1, 0, 0, 0), (0, 0, spawn_z+cg_model_z), ground)
        # 旧Ground的delta=CG_NED.z-terrain0恰在名义支撑点接地时为0。
        self.assertAlmostEqual(-cg[2]-bus.terrain15_m[0], 0, places=14)
        self.assertEqual(calls, [(0, 0)])
        self.assertAlmostEqual(reference['support_enu_m'][2], 0, places=14)
        self.assertEqual(reference['raw_terrain_enu_m'], 0)
        # SDF圆柱底部base_z-.210仍保留5mm名义间隙，不进入真实地面。
        base_z = -bus.terrain15_m[0]-cg_model_z
        self.assertAlmostEqual(base_z, spawn_z)
        self.assertAlmostEqual(base_z-.210, .005)
        self.assertAlmostEqual(bus.temperature_K, 288.15-.0065*(20+cg[2]))

    def test_ground_reference_uses_tilted_support_xy_on_slope(self):
        q, cg, offset = (math.cos(.15), 0, math.sin(.15), 0), (4, 5, 6), (.1, -.02, .2594)
        calls = []
        def ground(e, n):
            calls.append((e, n))
            return 1+.2*e-.1*n
        bus, reference = env.ground_reference_environment(metadata(), cg, q, offset, ground)
        # 独立展开Ry(.3)投影，验证ENU/NED轴序和支撑参考面符号。
        n = math.cos(.3)*offset[0]+math.sin(.3)*offset[2]
        d = -math.sin(.3)*offset[0]+math.cos(.3)*offset[2]
        support = (cg[0]+offset[1], cg[1]+n, cg[2]-d)
        self.assertEqual(len(calls), 1)
        for actual, expected in zip(calls[0], support[:2]):
            self.assertAlmostEqual(actual, expected, places=14)
        raw_ground = 1+.2*support[0]-.1*support[1]
        self.assertAlmostEqual(reference['raw_terrain_enu_m'], raw_ground)
        self.assertAlmostEqual(bus.terrain15_m[0], -raw_ground-d)
        # delta应直接等于支撑点在NED中的穿透量，不能查询CG下方代替。
        self.assertAlmostEqual(-cg[2]-bus.terrain15_m[0], -support[2]+raw_ground)
        self.assertNotEqual(raw_ground, 1+.2*cg[0]-.1*cg[1])
        self.assertEqual(bus.temperature_K, 288.15-.0065*(20+cg[2]))

    def test_sdf_defaults_are_explicit(self):
        world = ET.fromstring('<world><spherical_coordinates><latitude_deg>32</latitude_deg>'
                              '<longitude_deg>119</longitude_deg></spherical_coordinates></world>')
        meta = env.world_metadata(world)
        self.assertEqual(meta['temperature_sea_level_K'], 288.15)
        self.assertEqual(meta['magnetic_enu_tesla'], env.SDF_MAGNETIC_ENU_TESLA)
        self.assertEqual(meta['wind_enu'], (0, 0, 0))

    def test_geodetic_origin_and_vertical(self):
        lat, lon, alt = env.ned_to_geodetic((0, 0, 0), 32, 119, 20)
        self.assertAlmostEqual(lat, 32, places=12)
        self.assertAlmostEqual(lon, 119, places=12)
        self.assertAlmostEqual(alt, 20, places=7)
        lat, lon, alt = env.ned_to_geodetic((0, 0, -100), 32, 119, 20)
        self.assertAlmostEqual(alt, 120, places=7)
        self.assertGreater(env.ned_to_geodetic((100, 0, 0), 32, 119, 20)[0], 32)
        self.assertGreater(env.ned_to_geodetic((0, 100, 0), 32, 119, 20)[1], 119)

    def test_env_wire_contract(self):
        meta = metadata()
        values = [1, 2, 3, 1, 0, 0, 0, 4, 5, 6, 7, 8, 9,
                  *meta['gravity_enu'], *meta['wind_enu'],
                  *(meta[n] for n in env.Atmosphere.__dataclass_fields__), 32, 119, 20, 0]
        payload = env.ENV_WIRE.pack(env.ENV_MAGIC, 1, 256, 1, 7, 24000000, 28000000, 24000000, *values)
        decoded = env.decode_environment_frame(payload)
        self.assertEqual(decoded.seq, 7)
        self.assertEqual(decoded.base_linear_velocity_enu, (4, 5, 6))
        self.assertEqual(decoded.worldmeta['gravity_enu'], meta['gravity_enu'])
        for offset, fmt, value in ((0, '<I', 0), (12, '<I', 0), (40, '<q', 0), (48, '<d', float('nan'))):
            changed = bytearray(payload)
            struct.pack_into(fmt, changed, offset, value)
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                env.decode_environment_frame(changed)
        with self.assertRaises(ValueError):
            env.decode_environment_frame(payload[:-1])

    def test_real_mesh_cache_matches_scene_query_without_reparse(self):
        base = PX4.parent/'px4-gazebo-assets/worlds/geo_32_217857_119_105878/world.sdf'
        root = ET.parse(base).getroot()
        source_world = root.find('world')
        selected = None
        for model in source_world.findall('model'):
            if not model.get('name', '').startswith('tile_'):
                continue
            x, y, *_ = map(float, model.findtext('pose').split())
            if x == 250 and y == 250:
                selected = copy.deepcopy(model)
                break
        self.assertIsNotNone(selected)
        world = ET.Element('world')
        world.append(selected)
        for uri in world.findall('.//mesh/uri'):
            uri.text = str((base.parent/uri.text).resolve())
        spec = importlib.util.spec_from_file_location('scene02_prepare', PX4/'scenarios/02_rocket_two_axis_pod/prepare_world.py')
        prepare = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(prepare)
        points = [(5.25, 5), (10.25, 5), (31.25, 31.25)]
        expected = prepare.terrain_surfaces(world, points)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'world.sdf'
            ET.ElementTree(world).write(path)
            cache = env.TerrainCache.from_world(path)
            with patch.object(env.ET, 'parse', side_effect=AssertionError('查询不应重读网格')):
                for point, (height, normal) in zip(points, expected):
                    self.assertAlmostEqual(cache.height(*point), height, places=12)
                    self.assertEqual(cache.surface(*point)[1], normal)
                with self.assertRaises(ValueError):
                    cache.height(-1000, -1000)


if __name__ == '__main__':
    unittest.main()
