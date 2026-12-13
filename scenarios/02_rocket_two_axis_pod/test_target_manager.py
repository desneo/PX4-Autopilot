#!/usr/bin/env python3

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest import mock
import xml.etree.ElementTree as ET


HERE = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location("target_manager", HERE / "target_manager.py")
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


class FakeTerrain:
    origin_elevation = 4.019969
    center_latitude = 32.21785737811048
    center_longitude = 119.1058778440883

    def maximum_route_height(self, _start, _end):
        return 2.0


class TargetManagerTest(unittest.TestCase):
    def payload(self, **changes):
        value = {
            "model": "xiaomotuo",
            "speed": 35,
            "altitude": 104.019969,
            "distance": 2000,
            "direction": "east_west",
        }
        value.update(changes)
        return value

    def continuous_payload(self, **changes):
        value = {
            "mode": "continuous", "model": "xiaomotuo", "speed": 35,
            "altitude": 104.019969, "latitude": FakeTerrain.center_latitude,
            "longitude": FakeTerrain.center_longitude, "heading": 73.5,
        }
        value.update(changes)
        return value

    def group_payload(self, **changes):
        value = {
            **self.payload(),
            "count": 4,
            "trajectory": "circle",
            "formation_enabled": True,
            "lateral_spacing": 30,
            "altitude_step": 5,
            "radius": 300,
            "clockwise": True,
        }
        value.update(changes)
        return value

    def stationary_payload(self, **changes):
        value = self.payload(trajectory="stationary", distance=500)
        del value["speed"]
        value.update(changes)
        return value

    def test_stationary_models_directions_and_formation_geometry(self):
        for model in MODULE.MODEL_RULES:
            for direction in MODULE.DIRECTIONS:
                for count in (1, 4):
                    with self.subTest(model=model, direction=direction, count=count):
                        config = MODULE.validate_group_config(self.stationary_payload(
                            model=model, direction=direction, count=count,
                            lateral_spacing=30, altitude_step=5,
                        ), FakeTerrain())
                        self.assertEqual(config.speed, 0)
                        self.assertAlmostEqual(math.hypot(*config.source_xy), 500)
                        for index, member in enumerate(config.members):
                            offset = tuple(member.source_xy[axis] - config.source_xy[axis]
                                           for axis in (0, 1))
                            self.assertAlmostEqual(offset[0], -math.sin(member.yaw) * index * 30)
                            self.assertAlmostEqual(offset[1], math.cos(member.yaw) * index * 30)
                            self.assertEqual(member.altitude, config.altitude + index * 5)
                            self.assertEqual(member.system_id, 200 + index)
                            self.assertEqual(member.model_name, model if index == 0 else f"{model}_{index + 1}")
                            # 基准机机头朝向中心；编队成员保持相同朝向。
                            self.assertAlmostEqual(
                                math.cos(member.yaw) * config.source_xy[0]
                                + math.sin(member.yaw) * config.source_xy[1], -500,
                            )

    def test_stationary_speed_and_distance_validation(self):
        for speed in (0, 0.0):
            self.assertEqual(MODULE.validate_group_config(
                self.stationary_payload(speed=speed), FakeTerrain(),
            ).speed, 0)
        for speed in (1, -1, 35, True, False, None, "bad", math.nan, math.inf):
            with self.subTest(speed=speed), self.assertRaises(ValueError):
                MODULE.validate_group_config(self.stationary_payload(speed=speed), FakeTerrain())
        for distance in (100, 10000):
            self.assertEqual(MODULE.validate_group_config(
                self.stationary_payload(distance=distance), FakeTerrain(),
            ).distance, distance)
        for field, value in (("distance", 99), ("distance", 10001),
                             ("distance", True), ("distance", math.nan),
                             ("altitude", math.inf), ("direction", "bad"),
                             ("mode", "continuous")):
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                MODULE.validate_group_config(self.stationary_payload(**{field: value}), FakeTerrain())
        for trajectory in ("line", "continuous", "circle", "sine"):
            with self.subTest(trajectory=trajectory), self.assertRaises(ValueError):
                MODULE.validate_group_config(self.group_payload(trajectory=trajectory, speed=0), FakeTerrain())

    def test_stationary_checks_only_member_points_and_clearance(self):
        terrain = MODULE.TerrainMap.__new__(MODULE.TerrainMap)
        terrain.origin_elevation = FakeTerrain.origin_elevation
        # 只有悬停点附近有地形覆盖，通向中心的航线不在地图内。
        terrain.tiles = [{"center_enu_m": [500, 0], "size_m": [20, 20], "terrain_z_max_m": 2}]
        minimum_altitude = terrain.origin_elevation + 32
        MODULE.validate_group_config(self.stationary_payload(altitude=minimum_altitude), terrain)
        with self.assertRaisesRegex(ValueError, "悬停点地形30米"):
            MODULE.validate_group_config(self.stationary_payload(altitude=minimum_altitude - .01), terrain)
        with self.assertRaisesRegex(ValueError, "超出地形范围"):
            MODULE.validate_group_config(self.stationary_payload(
                count=2, lateral_spacing=30, altitude_step=0,
            ), terrain)
        terrain.tiles.append({"center_enu_m": [500, -30], "size_m": [20, 20], "terrain_z_max_m": 100})
        with self.assertRaisesRegex(ValueError, "第 2 架.*"):
            MODULE.validate_group_config(self.stationary_payload(
                count=2, lateral_spacing=30, altitude_step=0,
            ), terrain)

    def test_stationary_qgc_reports_zero_velocity_and_fixed_position(self):
        config = MODULE.validate_group_config(self.stationary_payload(), FakeTerrain()).members[0]
        with mock.patch.object(MODULE.socket, "socket") as socket, mock.patch.object(
            MODULE.time, "monotonic", side_effect=(100.0, 100.0, 101.0),
        ):
            proxy = MODULE.MavlinkTargetProxy(("127.0.0.1", 14550), 200)
            for _ in range(2):
                proxy.update(config, (500, 0, 100, 0, False),
                             FakeTerrain.center_latitude, FakeTerrain.center_longitude,
                             FakeTerrain.origin_elevation)
        positions = [struct.unpack("<IiiiihhhH", call.args[0][10:-2])
                     for call in socket.return_value.sendto.call_args_list if call.args[0][7] == 33]
        self.assertEqual(len(positions), 2)
        self.assertEqual(positions[0][1:], positions[1][1:])
        self.assertEqual(positions[0][5:8], (0, 0, 0))
        self.assertEqual(positions[0][-1], 27000)

    def test_group_config_assigns_unique_names_sysids_and_offsets(self):
        config = MODULE.validate_group_config(self.group_payload(), FakeTerrain(), 200)
        self.assertEqual(config.count, 4)
        self.assertEqual(
            [member.model_name for member in config.members],
            ["xiaomotuo", "xiaomotuo_2", "xiaomotuo_3", "xiaomotuo_4"],
        )
        self.assertEqual([member.system_id for member in config.members], [200, 201, 202, 203])
        self.assertEqual([member.altitude for member in config.members], [104.019969, 109.019969, 114.019969, 119.019969])
        self.assertAlmostEqual(config.members[0].source_xy[1], 0)
        self.assertAlmostEqual(config.members[1].source_xy[1], -30)
        self.assertAlmostEqual(config.members[3].source_xy[1], -90)

    def test_group_config_rejects_invalid_count_formation_and_shape(self):
        invalid_payloads = (
            self.group_payload(count=0),
            self.group_payload(count=5),
            self.group_payload(count=2.5),
            self.group_payload(formation_enabled=False),
            self.group_payload(lateral_spacing=0),
            self.group_payload(radius=90, lateral_spacing=30),
            self.group_payload(trajectory="sine", amplitude=0, wavelength=200),
            self.group_payload(trajectory="sine", amplitude=30, wavelength=10),
            self.group_payload(trajectory="unknown"),
        )
        for payload in invalid_payloads:
            with self.subTest(payload=payload):
                with self.assertRaises(ValueError):
                    MODULE.validate_group_config(payload, FakeTerrain(), 200)
        with self.assertRaisesRegex(ValueError, "超过 254"):
            MODULE.validate_group_config(self.group_payload(), FakeTerrain(), 252)

    def test_sine_formation_offset_follows_actual_curve_normal(self):
        config = MODULE.validate_group_config(self.group_payload(
            count=2,
            trajectory="sine",
            amplitude=100,
            wavelength=200,
        ), FakeTerrain(), 200)
        follower_start = config.members[1].source_xy
        self.assertAlmostEqual(
            follower_start[0], MODULE._group_path_points(config, 30)[0][0]
        )
        self.assertAlmostEqual(
            follower_start[1], MODULE._group_path_points(config, 30)[0][1]
        )
        self.assertGreater(follower_start[0], config.source_xy[0])
        self.assertGreater(follower_start[1], -30)

    def test_group_trajectory_command_and_collision_are_per_entity(self):
        config = MODULE.validate_group_config(self.group_payload(count=3), FakeTerrain(), 200)

        class Manager:
            def __init__(self):
                self.lock = threading.RLock()
                self.qgc_address = ("127.0.0.1", 14550)
                self.mavlink_system_id = 200
                self.terrain = FakeTerrain()
                self.trajectory = []
                self.status = []

            def publish_trajectory(self, value):
                self.trajectory.append(value)

            def publish_status(self, state, message, model=None, **details):
                self.status.append((state, message, model, details))

        manager = Manager()
        with mock.patch.object(MODULE.socket, "socket"):
            session = MODULE.TargetGroupSession(manager, config)
        command = session.trajectory_command().split()
        self.assertEqual(command[:3], ["START_GROUP", "circle", "3"])
        self.assertEqual(command[-3:], ["xiaomotuo", "xiaomotuo_2", "xiaomotuo_3"])
        self.assertEqual(float(command[11]), -1)
        session.on_collision("xiaomotuo_2", 17.5)
        self.assertEqual(len(manager.trajectory), 1)
        crash_parts = manager.trajectory[0].split()
        self.assertEqual(crash_parts[:2], ["CRASH", "xiaomotuo_2"])
        self.assertTrue(math.isfinite(float(crash_parts[2])))
        self.assertEqual(session.sessions[1].state, "crashing")
        self.assertEqual(manager.status[-1][0], "running")
        self.assertEqual(manager.status[-1][3]["targets"][1]["state"], "crashing")
        session.sessions[0]._status("running", "QGC 状态发送失败，将继续重试")
        self.assertEqual(
            manager.status[-1][3]["target_models"],
            ["xiaomotuo", "xiaomotuo_2", "xiaomotuo_3"],
        )

    def test_trajectory_status_dispatches_crashed_event(self):
        manager = MODULE.TargetManager.__new__(MODULE.TargetManager)
        manager.lock = threading.RLock()
        manager.session = mock.Mock()
        manager.on_trajectory_status(SimpleNamespace(
            data="CRASHED xiaomotuo_2 100.5 -20.0 3.25",
        ))
        manager.session.on_crashed.assert_called_once_with("xiaomotuo_2")

    def test_terrain_ground_height_interpolates_dae_and_falls_back(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            assets = root / "assets"
            assets.mkdir()
            # 构造一个斜坡瓦片：z = 0.02 * lx + 10.0（lx ∈ [-50, 50], ly ∈ [-50, 50]）
            (assets / "tile_00_00.dae").write_text(
                """<?xml version="1.0" encoding="utf-8"?>
<COLLADA version="1.4.1">
  <library_geometries>
    <geometry id="mesh0">
      <mesh>
        <source id="pos">
          <float_array id="pos-arr" count="12">-50 -50 9 50 -50 11 50 50 11 -50 50 9</float_array>
        </source>
        <vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices>
        <triangles count="2">
          <input semantic="VERTEX" source="#verts" offset="0"/>
          <p>0 1 2 0 2 3</p>
        </triangles>
      </mesh>
    </geometry>
  </library_geometries>
</COLLADA>""",
                encoding="utf-8",
            )
            meta = root / "metadata.json"
            meta.write_text(
                json.dumps({
                    "origin_elevation_source_m": 4.0,
                    "center_wgs84": {"latitude_deg": 32.0, "longitude_deg": 119.0},
                    "tiles": [
                        {
                            "name": "tile_00_00",
                            "center_enu_m": [100.0, 200.0],
                            "size_m": [100.0, 100.0],
                            "mesh_uri": "assets/tile_00_00.dae",
                            "terrain_z_min_m": 9.0,
                            "terrain_z_max_m": 11.0,
                        },
                        {
                            "name": "tile_missing",
                            "center_enu_m": [300.0, 200.0],
                            "size_m": [100.0, 100.0],
                            "mesh_uri": "assets/missing.dae",
                            "terrain_z_min_m": 7.5,
                            "terrain_z_max_m": 12.0,
                        },
                    ],
                }),
                encoding="utf-8",
            )
            terrain = MODULE.TerrainMap(meta, assets)
            self.assertAlmostEqual(terrain.ground_height(100.0, 200.0), 10.0, places=5)
            self.assertAlmostEqual(terrain.ground_height(125.0, 210.0), 10.5, places=5)
            # 再次查询命中缓存
            self.assertIn("tile_00_00", terrain._tile_mesh_cache)
            self.assertAlmostEqual(terrain.ground_height(75.0, 190.0), 9.5, places=5)
            # 缺失 DAE 文件回退 terrain_z_min_m，越界回退 0.0
            self.assertAlmostEqual(terrain.ground_height(300.0, 200.0), 7.5, places=5)
            self.assertAlmostEqual(terrain.ground_height(9999.0, 9999.0), 0.0, places=5)

    def test_trajectory_status_accepts_dynamic_yaw(self):
        manager = MODULE.TargetManager.__new__(MODULE.TargetManager)
        manager.lock = threading.RLock()
        manager.session = mock.Mock()
        manager.on_trajectory_status(SimpleNamespace(
            data="POSE xiaomotuo_2 10 20 100 35 0 1.25",
        ))
        manager.session.on_truth.assert_called_once_with(
            "xiaomotuo_2", 10.0, 20.0, 100.0, 35.0, False, 1.25,
        )

    def test_continuous_coordinates_round_trip_without_terrain_restrictions(self):
        latitude, longitude = MODULE.coordinate_offset(
            FakeTerrain.center_latitude, FakeTerrain.center_longitude, 16000, -12000,
        )
        terrain = FakeTerrain()
        terrain.maximum_route_height = mock.Mock(side_effect=AssertionError("不应查询地形"))
        config = MODULE.validate_config(self.continuous_payload(
            latitude=latitude, longitude=longitude, altitude=-100, heading=-450,
        ), terrain)
        self.assertAlmostEqual(config.source_xy[0], 16000)
        self.assertAlmostEqual(config.source_xy[1], -12000)
        self.assertEqual(config.altitude, -100)
        self.assertEqual(config.heading, 270)
        self.assertAlmostEqual(config.yaw, -math.pi)
        self.assertAlmostEqual(config.velocity_unit[0], -1)
        self.assertAlmostEqual(config.velocity_unit[1], 0)

    def test_continuous_requires_all_numeric_parameters(self):
        for field in ("speed", "altitude", "latitude", "longitude", "heading"):
            with self.subTest(field=field):
                payload = self.continuous_payload()
                del payload[field]
                with self.assertRaises(ValueError):
                    MODULE.validate_config(payload, FakeTerrain())
            for invalid in (None, True, "bad", float("nan"), float("inf")):
                with self.subTest(field=field, invalid=invalid):
                    with self.assertRaises(ValueError):
                        MODULE.validate_config(
                            self.continuous_payload(**{field: invalid}), FakeTerrain(),
                        )

    def test_continuous_validates_geographic_bounds_mode_and_speed(self):
        for changes in (
            {"latitude": 90.1}, {"latitude": -90.1},
            {"longitude": 180.1}, {"longitude": -180.1},
            {"mode": "bad"}, {"mode": {}}, {"model": "bad"},
            {"speed": 24.9}, {"speed": 65.1},
            {"model": "xiaobianfu", "speed": 35},
        ):
            with self.subTest(changes=changes):
                with self.assertRaises(ValueError):
                    MODULE.validate_config(self.continuous_payload(**changes), FakeTerrain())
        for latitude, longitude in ((-90, -180), (90, 180)):
            MODULE.validate_config(self.continuous_payload(
                latitude=latitude, longitude=longitude,
                model="xiaobianfu", speed=18,
            ), FakeTerrain())

    def test_continuous_model_pose_and_trajectory_use_same_heading(self):
        config = MODULE.validate_config(self.continuous_payload(), FakeTerrain())
        manager = SimpleNamespace(
            qgc_address=("127.0.0.1", 14550), mavlink_system_id=200,
            terrain=FakeTerrain(), runtime_dir=Path("/tmp/test-target-manager"),
            assets_root=Path("/tmp/test-assets"), world="test", lock=threading.RLock(),
        )
        with mock.patch.object(MODULE.socket, "socket"):
            session = MODULE.TargetSession(manager, config)
        with mock.patch.object(MODULE, "make_visual_model"), mock.patch.object(
            session, "_run_gz_service", return_value=True,
        ) as service:
            session.create_model()
        request = service.call_args.args[2]
        self.assertIn("z: 100.000000000", request)
        self.assertIn(f"z: {math.sin(config.yaw / 2):.12f}", request)
        command = session.trajectory_command().split()
        self.assertEqual(command[:2], ["START_CONTINUOUS", "xiaomotuo"])
        self.assertEqual(len(command), 7)
        self.assertAlmostEqual(float(command[4]), 100)
        self.assertAlmostEqual(float(command[6]), config.yaw)

    def test_continuous_mavlink_reports_actual_heading_and_velocity(self):
        config = MODULE.validate_config(self.continuous_payload(), FakeTerrain())
        with mock.patch.object(MODULE.socket, "socket") as socket:
            proxy = MODULE.MavlinkTargetProxy(("127.0.0.1", 14550), 200)
            proxy.update(config, (0, 0, 100, 35, False),
                         FakeTerrain.center_latitude, FakeTerrain.center_longitude,
                         FakeTerrain.origin_elevation)
        frames = {call.args[0][7]: call.args[0] for call in socket.return_value.sendto.call_args_list}
        position = struct.unpack("<IiiiihhhH", frames[33][10:-2])
        self.assertEqual(position[-1], 7350)
        self.assertEqual(position[5], round(3500 * math.cos(math.radians(73.5))))
        self.assertEqual(position[6], round(3500 * math.sin(math.radians(73.5))))
        self.assertEqual(position[3], 104020)

    def test_qgc_attitude_decodes_with_reference_mavlink_dialect(self):
        # 使用仓库自带的生成式解析器校验完整帧及 CRC，避免只复查手工打包格式。
        dialect_path = HERE.parents[1] / (
            "src/modules/mavlink/mavlink/pymavlink/dialects/v20/common.py"
        )
        spec = importlib.util.spec_from_file_location("target_reference_mavlink", dialect_path)
        dialect = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(dialect)
        configs = [MODULE.validate_config(self.payload(direction=direction), FakeTerrain())
                   for direction in MODULE.DIRECTIONS]
        configs.extend(MODULE.validate_config(
            self.continuous_payload(heading=heading), FakeTerrain(),
        ) for heading in (0, 90, 180, 270, 73.5, -45, 719.5))
        for config in configs:
            for done in (False, True):
                with self.subTest(mode=config.mode, heading=config.heading, done=done):
                    with mock.patch.object(MODULE.socket, "socket") as socket:
                        proxy = MODULE.MavlinkTargetProxy(("127.0.0.1", 14550), 200)
                        proxy.update(config, (0, 0, 100, config.speed, done),
                                     FakeTerrain.center_latitude, FakeTerrain.center_longitude,
                                     FakeTerrain.origin_elevation)
                    parser = dialect.MAVLink(None)
                    messages = [parser.parse_char(call.args[0])
                                for call in socket.return_value.sendto.call_args_list]
                    by_type = {message.get_type(): message for message in messages}
                    attitude = by_type["ATTITUDE"]
                    yaw_deg = math.degrees(attitude.yaw) % 360.0
                    difference = (yaw_deg - config.heading + 180.0) % 360.0 - 180.0
                    self.assertAlmostEqual(difference, 0, places=4)
                    self.assertEqual(attitude.roll, 0)
                    self.assertEqual(attitude.pitch, 0)
                    self.assertEqual((attitude.rollspeed, attitude.pitchspeed, attitude.yawspeed), (0, 0, 0))
                    self.assertEqual(attitude.get_srcSystem(), 200)
                    position = by_type["GLOBAL_POSITION_INT"]
                    self.assertEqual(attitude.time_boot_ms, position.time_boot_ms)
                    self.assertAlmostEqual(position.hdg / 100, config.heading, places=2)
                    if done:
                        self.assertEqual((position.vx, position.vy), (0, 0))
                    else:
                        course = math.degrees(math.atan2(position.vy, position.vx)) % 360
                        difference = (yaw_deg - course + 180.0) % 360.0 - 180.0
                        self.assertAlmostEqual(difference, 0, delta=0.02)

    def test_qgc_attitude_updates_at_five_hz(self):
        config = MODULE.validate_config(self.payload(), FakeTerrain())
        with mock.patch.object(MODULE.socket, "socket") as socket, mock.patch.object(
            MODULE.time, "monotonic", side_effect=(100.0, 100.0, 100.1, 100.21),
        ):
            proxy = MODULE.MavlinkTargetProxy(("127.0.0.1", 14550), 200)
            for _ in range(3):
                proxy.update(config, (0, 0, 100, 35, False),
                             FakeTerrain.center_latitude, FakeTerrain.center_longitude,
                             FakeTerrain.origin_elevation)
        attitudes = [call.args[0] for call in socket.return_value.sendto.call_args_list
                     if call.args[0][7] == 30]
        self.assertEqual(len(attitudes), 2)
        for frame in attitudes:
            values = struct.unpack("<Iffffff", frame[10:-2])
            self.assertAlmostEqual(values[3], -math.pi / 2, places=6)

    def test_qgc_encoding_error_is_retried_without_stopping_session(self):
        manager = SimpleNamespace(
            qgc_address=("127.0.0.1", 14550), mavlink_system_id=200,
            terrain=FakeTerrain(), lock=threading.RLock(), publish_status=mock.Mock(),
        )
        config = MODULE.validate_config(self.continuous_payload(), FakeTerrain())
        with mock.patch.object(MODULE.socket, "socket"):
            session = MODULE.TargetSession(manager, config)
        session.on_truth(config.model, 0, 0, 100, 35, False)
        session.mavlink_proxy.update = mock.Mock(side_effect=[struct.error("超出编码范围"), None])
        session._send_mavlink()
        self.assertTrue(session.mavlink_failed)
        self.assertFalse(session.stop_event.is_set())
        session._send_mavlink()
        self.assertFalse(session.mavlink_failed)
        self.assertIn("恢复", manager.publish_status.call_args.args[1])

    def test_model_specific_speed_ranges(self):
        with self.assertRaisesRegex(ValueError, "25～65"):
            MODULE.validate_config(self.payload(speed=10), FakeTerrain())
        bat = MODULE.validate_config(
            self.payload(model="xiaobianfu", speed=18), FakeTerrain()
        )
        self.assertEqual(bat.speed, 18)
        with self.assertRaisesRegex(ValueError, "10～30"):
            MODULE.validate_config(
                self.payload(model="xiaobianfu", speed=35), FakeTerrain()
            )

    def test_direction_geometry_crosses_center_and_ends_500_metres_beyond(self):
        east = MODULE.validate_config(self.payload(), FakeTerrain())
        self.assertEqual(east.source_xy, (2000, 0))
        self.assertEqual(east.endpoint_xy, (-500, 0))
        northeast = MODULE.validate_config(
            self.payload(direction="northeast_45"), FakeTerrain()
        )
        self.assertAlmostEqual(math.hypot(*northeast.source_xy), 2000)
        self.assertAlmostEqual(math.hypot(*northeast.endpoint_xy), 500)
        self.assertGreater(northeast.source_xy[0], 0)
        self.assertGreater(northeast.source_xy[1], 0)
        self.assertLess(northeast.endpoint_xy[0], 0)
        self.assertLess(northeast.endpoint_xy[1], 0)

    def test_rejects_low_altitude_and_distance(self):
        with self.assertRaisesRegex(ValueError, "最高地形30米"):
            MODULE.validate_config(self.payload(altitude=35), FakeTerrain())
        with self.assertRaisesRegex(ValueError, "100～10000"):
            MODULE.validate_config(self.payload(distance=99), FakeTerrain())
        with self.assertRaisesRegex(ValueError, "100～10000"):
            MODULE.validate_config(self.payload(distance=10001), FakeTerrain())
        self.assertEqual(
            MODULE.validate_config(self.payload(distance=100), FakeTerrain()).distance,
            100,
        )
        self.assertEqual(
            MODULE.validate_config(self.payload(distance=10000), FakeTerrain()).distance,
            10000,
        )

    def test_coordinate_offset_uses_east_and_north_axes(self):
        latitude, longitude = MODULE.coordinate_offset(32.0, 119.0, 1000, 0)
        self.assertAlmostEqual(latitude, 32.0)
        self.assertGreater(longitude, 119.0)
        latitude, longitude = MODULE.coordinate_offset(32.0, 119.0, 0, 1000)
        self.assertGreater(latitude, 32.0)
        self.assertAlmostEqual(longitude, 119.0)

    def test_visual_model_strips_runtime_systems_but_keeps_visuals(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source.sdf"
            output = root / "run" / "visual.sdf"
            source.write_text(
                "<sdf version='1.9'><model name='source'><pose>0 0 1 0 0 0</pose>"
                "<link name='base_link'><sensor name='imu' type='imu'/>"
                "<collision name='body'><geometry><box><size>1 1 1</size>"
                "</box></geometry></collision><visual name='body'><geometry><box>"
                "<size>1 1 1</size></box></geometry></visual></link>"
                "<plugin name='flight' filename='libflight.so'/></model></sdf>"
            )
            MODULE.make_visual_model(source, output, "xiaomotuo")
            model = ET.parse(output).getroot().find("model")
            self.assertEqual(model.get("name"), "xiaomotuo")
            self.assertEqual(model.findtext("static"), "true")
            self.assertEqual(model.findtext("pose"), "0 0 0 0 0 0")
            self.assertIsNotNone(model.find(".//visual"))
            self.assertIsNone(model.find(".//sensor"))
            self.assertIsNone(model.find(".//collision"))
            self.assertIsNone(model.find(".//plugin"))

    def test_mavlink2_heartbeat_matches_reference_frame(self):
        payload = struct.pack("<IBBBBB", 0, 1, 0, 129, 4, 3)
        frame = MODULE.mavlink2_frame(0, payload, 50, 0, 200)
        self.assertEqual(
            frame.hex(),
            "fd09000000c801000000000000000100810403b14a",
        )

    def test_mavlink_proxy_is_send_only_and_uses_dedicated_system_id(self):
        class FakeSocket:
            def __init__(self):
                self.sent = []

            def sendto(self, data, address):
                self.sent.append((data, address))

            def close(self):
                pass

        fake = FakeSocket()
        with mock.patch.object(MODULE.socket, "socket", return_value=fake):
            proxy = MODULE.MavlinkTargetProxy(("127.0.0.1", 14550), 200)
            config = MODULE.TargetConfig(
                "xiaomotuo", 35, 104.019969, 2000, "east_west",
            )
            proxy.update(
                config,
                (1000, 0, 100, 35, False),
                32.217857,
                119.105878,
                4.019969,
            )
        self.assertEqual([frame[7] for frame, _ in fake.sent], [0, 30, 33, 74, 24])
        self.assertTrue(all(frame[5] == 200 for frame, _ in fake.sent))
        self.assertTrue(all(address == ("127.0.0.1", 14550) for _, address in fake.sent))

    def test_target_contact_freezes_trajectory_even_at_zero_relative_speed(self):
        class FakeManager:
            def __init__(self):
                self.lock = threading.RLock()
                self.qgc_address = ("127.0.0.1", 14550)
                self.mavlink_system_id = 200
                self.trajectory = []
                self.status = []

            def publish_trajectory(self, value):
                self.trajectory.append(value)

            def publish_status(self, state, message, model=None):
                self.status.append((state, message, model))

        class FakeSocket:
            def close(self):
                pass

        manager = FakeManager()
        config = MODULE.TargetConfig(
            "xiaomotuo", 35, 104.019969, 2000, "east_west",
        )
        with mock.patch.object(MODULE.socket, "socket", return_value=FakeSocket()):
            session = MODULE.TargetSession(manager, config)
        session.on_collision(0.0)
        self.assertTrue(session.collided_event.is_set())
        self.assertEqual(len(manager.trajectory), 1)
        self.assertEqual(manager.trajectory[0].split()[:2], ["CRASH", "xiaomotuo"])
        self.assertEqual(manager.status[-1][0], "collided")
        session.on_collision(35.0)
        self.assertEqual(len(manager.trajectory), 1)

    def test_group_session_removes_crashed_member_immediately_and_exits_when_all_destroyed(self):
        config = MODULE.validate_group_config(self.group_payload(count=2), FakeTerrain(), 200)

        class Manager:
            def __init__(self):
                self.lock = threading.RLock()
                self.qgc_address = ("127.0.0.1", 14550)
                self.mavlink_system_id = 200
                self.terrain = FakeTerrain()
                self.trajectory = []
                self.status = []

            def publish_trajectory(self, value):
                self.trajectory.append(value)

            def publish_status(self, state, message, model=None, **details):
                self.status.append((state, message, model, details))

        manager = Manager()
        with mock.patch.object(MODULE.socket, "socket"):
            group = MODULE.TargetGroupSession(manager, config)
        removed = []
        for item in group.sessions:
            item.model_created = True
            item.remove_model = lambda name=item.config.model_name: removed.append(name)

        # 第一架被撞并触地 -> 0 秒移除模型，第二架继续运行
        group.on_collision("xiaomotuo_2", 25.0)
        group.on_crashed("xiaomotuo_2")
        self.assertFalse(group._cleanup_crashed_members())
        self.assertEqual(removed, ["xiaomotuo_2"])
        self.assertIn("STOP xiaomotuo_2", manager.trajectory)
        self.assertEqual(group.sessions[1].state, "destroyed")
        self.assertEqual(manager.status[-1][0], "running")
        self.assertEqual(manager.status[-1][3]["target_models"], ["xiaomotuo"])
        self.assertEqual(manager.status[-1][3]["targets"][1]["state"], "destroyed")

        # 第二架也被撞并触地 -> 全部销毁，返回 True 触发会话退出回到 idle
        group.on_collision("xiaomotuo", 20.0)
        self.assertEqual(manager.status[-1][0], "collided")
        group.on_crashed("xiaomotuo")
        self.assertTrue(group._cleanup_crashed_members())
        self.assertTrue(group.all_destroyed)
        self.assertEqual(removed, ["xiaomotuo_2", "xiaomotuo"])


class TargetLifecycleTest(unittest.TestCase):
    payload = TargetManagerTest.payload
    continuous_payload = TargetManagerTest.continuous_payload

    def setUp(self):
        self.manager = MODULE.TargetManager.__new__(MODULE.TargetManager)
        self.manager.lock = threading.RLock()
        self.manager.terrain = FakeTerrain()
        self.manager.session = None
        self.manager.pending_config = None
        self.manager.worker = None
        self.manager.shutdown_event = threading.Event()
        self.manager.publish_status = mock.Mock()
        self.created = []
        self.trace = []
        created, trace = self.created, self.trace

        class Session:
            def __init__(self, manager, config):
                self.manager, self.config = manager, config
                self.state = "starting"
                self.stop_event = threading.Event()
                self.started = threading.Event()
                self.cleaning = threading.Event()
                self.allow_cleanup = threading.Event()
                self.allow_cleanup.set()
                self.fail_cleanup = False
                created.append(self)
                trace.append(("create", config.heading))

            def _status(self, state, message):
                self.state = state
                self.manager.publish_status(state, message, self.config.model)

            def run(self):
                if self.stop_event.is_set():
                    return
                self._status("running", "运行中")
                self.started.set()
                if not self.stop_event.wait(5):
                    raise RuntimeError("测试未及时停止会话")

            def cleanup(self):
                self.cleaning.set()
                if not self.allow_cleanup.wait(5):
                    raise RuntimeError("测试未释放清理屏障")
                if self.fail_cleanup:
                    raise RuntimeError("模型移除失败")
                trace.append(("clean", self.config.heading))

        self.patch = mock.patch.object(MODULE, "TargetSession", Session)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        self.addCleanup(self.finish)

    def finish(self):
        for session in self.created:
            session.fail_cleanup = False
            session.allow_cleanup.set()
        self.manager.shutdown()

    def wait_for(self, predicate):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.005)
        self.fail("未等到预期会话状态")

    def start_first(self):
        self.manager.start(self.continuous_payload(heading=10))
        self.wait_for(lambda: len(self.created) == 1 and self.created[0].started.is_set())
        return self.created[0]

    def test_replacement_waits_for_cleanup_and_keeps_latest_valid_start(self):
        first = self.start_first()
        first.allow_cleanup.clear()
        self.manager.start(self.continuous_payload(heading=20))
        self.assertTrue(first.cleaning.wait(3))
        self.manager.start(self.continuous_payload(heading=30))
        self.manager.start(self.continuous_payload(latitude=91))
        self.assertEqual(len(self.created), 1)
        first.allow_cleanup.set()
        self.wait_for(lambda: len(self.created) == 2 and self.created[1].started.is_set())
        self.assertEqual(self.trace[:3], [("create", 10), ("clean", 10), ("create", 30)])

    def test_stop_cancels_pending_replacement(self):
        first = self.start_first()
        first.allow_cleanup.clear()
        self.manager.start(self.continuous_payload(heading=20))
        self.assertTrue(first.cleaning.wait(3))
        self.manager.stop()
        first.allow_cleanup.set()
        self.wait_for(lambda: self.manager.worker is None)
        self.assertEqual(len(self.created), 1)
        self.assertIsNone(self.manager.session)
        self.assertEqual(self.manager.publish_status.call_args.args[0], "idle")

    def test_invalid_commands_and_legacy_start_preserve_running_session(self):
        first = self.start_first()
        for message in (
            "broken", "[]", '{"command":"unknown"}',
            json.dumps({"command": "start", **self.continuous_payload(heading=None)}),
            json.dumps({"command": "start", **self.payload()}),
        ):
            self.manager.on_command(SimpleNamespace(data=message))
            self.assertIs(self.manager.session, first)
            self.assertFalse(first.stop_event.is_set())
            self.assertEqual(self.manager.publish_status.call_args.args[0], "running")
            self.assertIn("error", self.manager.publish_status.call_args.kwargs)

    def test_cleanup_failure_blocks_replacement_and_can_be_retried(self):
        first = self.start_first()
        first.fail_cleanup = True
        self.manager.start(self.continuous_payload(heading=20))
        self.wait_for(lambda: self.manager.worker is None)
        self.assertIs(self.manager.session, first)
        self.assertIsNone(self.manager.pending_config)
        self.assertEqual(len(self.created), 1)
        self.assertEqual(self.manager.publish_status.call_args.args[0], "error")
        first.fail_cleanup = False
        self.manager.stop()
        self.wait_for(lambda: self.manager.worker is None)
        self.assertIsNone(self.manager.session)

    def test_continuous_start_replaces_collided_session(self):
        first = self.start_first()
        first.state = "collided"
        self.manager.start(self.continuous_payload(model="xiaobianfu", speed=18))
        self.wait_for(lambda: len(self.created) == 2 and self.created[1].started.is_set())
        self.assertEqual(self.created[1].config.model, "xiaobianfu")

if __name__ == "__main__":
    unittest.main()
