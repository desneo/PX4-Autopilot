#!/usr/bin/env python3

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import random
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest import mock


HERE = Path(__file__).resolve().parent
FRIENDLY_MODELS = tuple(
    f"{base}_{index}"
    for base in (
        "rocket_two_axis_pod", "rocket_aisheng_d75", "rocket_aisheng_d65",
        "rocket_zhongke_d80", "rocket_jielian_a2416a", "rocket_hf_2603",
    )
    for index in range(1, 11)
)
SPEC = importlib.util.spec_from_file_location("radar_manager", HERE / "radar_manager.py")
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


class FakeTerrain:
    origin_elevation = 4.019969
    center_latitude = 32.217857
    center_longitude = 119.105878

    @staticmethod
    def line_of_sight(_observation):
        return True


class RadarManagerTest(unittest.TestCase):
    def make_manager(self):
        manager = object.__new__(MODULE.RadarManager)
        manager.terrain = FakeTerrain()
        manager.random = random.Random(20261017)
        manager.observations = {}
        manager.lock = threading.Lock()
        manager.tracks = {}
        manager.next_track_id = 1
        manager.sequence = 0
        manager.rate_hz = 1.0
        manager.active_targets = set()
        return manager

    def test_target_profiles_use_five_kilometre_nominal_ranges(self):
        self.assertEqual(MODULE.profile_for_model("xiaomotuo"), ("small_target", 5000.0))
        self.assertEqual(MODULE.profile_for_model("xiaobianfu"), ("small_target", 5000.0))
        self.assertEqual(MODULE.profile_for_model("xiaomotuo_4"), ("small_target", 5000.0))
        self.assertEqual(MODULE.profile_for_model("xiaobianfu_2"), ("small_target", 5000.0))
        self.assertIsNone(MODULE.profile_for_model("xiaomotuo_5"))
        self.assertIsNone(MODULE.profile_for_model("terrain"))

    def test_friendly_aircraft_are_ignored_by_both_pose_sources(self):
        manager = self.make_manager()
        for name in FRIENDLY_MODELS:
            with self.subTest(name=name):
                manager.on_poses(SimpleNamespace(pose=[SimpleNamespace(
                    name=name, position=SimpleNamespace(x=1000, y=0, z=100),
                )]))
                manager.on_target_pose(SimpleNamespace(data=f"POSE {name} 1000 0 100 35 0"))
                self.assertNotIn(name, manager.observations)

    def test_friendly_aircraft_do_not_create_or_coast_tracks(self):
        manager = self.make_manager()
        manager.observations = {
            name: MODULE.Observation(1000, 0, 100) for name in FRIENDLY_MODELS
        }
        for index, name in enumerate(FRIENDLY_MODELS, start=1):
            manager.tracks[name] = MODULE.Track(
                index, hits=2, confidence=0.99,
                last_measurement={"track_id": index, "state": "confirmed"},
            )
        for scan in range(1, 5):
            packet, count = manager._build_scan(scan)
            self.assertEqual(count, 0)
            self.assertEqual(json.loads(packet)["tracks"], [])
            self.assertEqual(manager.tracks, {})

    def test_zero_multiplier_removes_all_measurement_noise(self):
        manager = self.make_manager()
        manager.error_multiplier = 0.0
        observation = MODULE.Observation(1000.0, 0.0, 3.0, -35.0, 0.0, 0.0)
        measured = manager._measure(observation)
        self.assertEqual(measured["range_m"], 1000.0)
        self.assertEqual(measured["azimuth_deg"], 0.0)
        self.assertEqual(measured["elevation_deg"], 0.0)
        self.assertEqual(measured["radial_speed_m_s"], -35.0)

    def test_multiplier_scales_each_noise_standard_deviation(self):
        for multiplier in (0, 1, 2):
            manager = self.make_manager()
            manager.error_multiplier = multiplier
            manager.random = mock.Mock()
            manager.random.gauss.return_value = 0
            manager._measure(MODULE.Observation(1000, 0, 3))
            self.assertEqual(manager.random.gauss.call_args_list, [
                mock.call(0.0, 2.5 * multiplier), mock.call(0.0, .18 * multiplier),
                mock.call(0.0, .25 * multiplier), mock.call(0.0, .35 * multiplier),
            ])

    def test_invalid_noise_multiplier_does_not_start_or_change_scanning(self):
        for value in (-1, 101, True, float("nan"), float("inf"), "无效"):
            with self.subTest(value=value):
                manager = self.make_manager()
                manager.running = False
                manager.publish_status = mock.Mock()
                payload = {"command": "start", "rate_hz": 1,
                           "station_address": "127.0.0.1:15000", "error_multiplier": value}
                message = type("Message", (), {"data": json.dumps(payload)})()
                manager.on_command(message)
                self.assertFalse(manager.running)
                self.assertEqual(manager.publish_status.call_args.args[0], "error")

    def test_confirmed_scan_is_anonymous_and_contains_measured_fields(self):
        manager = self.make_manager()
        manager.observations = {
            "xiaomotuo": MODULE.Observation(2000.0, 0.0, 100.0, -35.0, 0.0, 0.0, 1.0),
            "xiaobianfu_2": MODULE.Observation(1000.0, 0.0, 100.0, 0.0, 10.0, 0.0, 1.0),
        }
        manager.observations.update({
            name: MODULE.Observation(500, 0, 100) for name in FRIENDLY_MODELS
        })
        first, first_count = manager._build_scan(1.0)
        self.assertEqual(first_count, 0)
        second, second_count = manager._build_scan(2.0)
        self.assertEqual(second_count, 2)
        payload = json.loads(second)
        self.assertEqual(payload["type"], "radar_tracks")
        self.assertEqual(payload["source"], "radar_center")
        self.assertEqual(len(payload["tracks"]), 2)
        self.assertNotIn("xiaomotuo", second.decode())
        self.assertNotIn("xiaobianfu", second.decode())
        self.assertNotIn("rocket_two_axis_pod", second.decode())
        self.assertEqual(set(manager.tracks), {"xiaomotuo", "xiaobianfu_2"})
        for track in payload["tracks"]:
            self.assertIn("track_id", track)
            self.assertIn("range_m", track)
            self.assertIn("radial_speed_m_s", track)
            self.assertIn("altitude_msl_m", track)
            self.assertEqual(track["state"], "confirmed")
            self.assertEqual(track["classification"], "small_target")

    def test_target_outside_nominal_and_fade_zone_is_not_detected(self):
        manager = self.make_manager()
        with mock.patch.object(manager.terrain, "line_of_sight") as line_of_sight:
            for distance in (5600.0, 1_000_000_000.0):
                with self.subTest(distance=distance):
                    target = MODULE.Observation(distance, 0.0, 100.0, sample_time=1.0)
                    self.assertFalse(manager._detected(target, 5000.0))
            line_of_sight.assert_not_called()

    def test_confirmed_track_coasts_three_scans_before_deletion(self):
        manager = self.make_manager()
        manager.observations = {
            "xiaobianfu": MODULE.Observation(1000.0, 0.0, 100.0, sample_time=1.0)
        }
        manager._build_scan(1.0)
        manager._build_scan(2.0)
        manager.observations.clear()
        for sequence in range(3):
            packet, count = manager._build_scan(3.0 + sequence)
            self.assertEqual(count, 1)
            self.assertEqual(json.loads(packet)["tracks"][0]["state"], "coasting")
        packet, count = manager._build_scan(6.0)
        self.assertEqual(count, 0)
        self.assertEqual(json.loads(packet)["tracks"], [])

    def test_station_validation(self):
        self.assertEqual(MODULE.parse_station("127.0.0.1:7790"), ("127.0.0.1", 7790))
        with self.assertRaisesRegex(ValueError, "主机:端口"):
            MODULE.parse_station("127.0.0.1")

    def test_static_target_trajectory_status_updates_observation(self):
        manager = self.make_manager()
        manager.lock = __import__("threading").Lock()
        message = type("Message", (), {"data": "POSE xiaobianfu 2000 0 100 18 0"})()
        manager.on_target_pose(message)
        observation = manager.observations["xiaobianfu"]
        self.assertEqual((observation.x, observation.y, observation.z), (2000.0, 0.0, 100.0))

        message = type(
            "Message", (),
            {"data": "POSE xiaobianfu_2 1900 20 110 18 0 -3.14159265359"},
        )()
        manager.on_target_pose(message)
        second = manager.observations["xiaobianfu_2"]
        self.assertEqual((second.x, second.y, second.z), (1900.0, 20.0, 110.0))

    def test_stopped_target_observation_is_removed_and_track_keeps_existing_coast_rule(self):
        manager = self.make_manager()
        manager.observations["xiaobianfu"] = MODULE.Observation(1000, 0, 100)
        manager._build_scan(1)
        manager._build_scan(2)
        message = type("Message", (), {"data": json.dumps({"state": "idle"})})()
        manager.on_target_status(message)
        self.assertNotIn("xiaobianfu", manager.observations)
        for index in range(3):
            packet, count = manager._build_scan(3 + index)
            self.assertEqual(count, 1)
            self.assertEqual(json.loads(packet)["tracks"][0]["state"], "coasting")
        packet, count = manager._build_scan(6)
        self.assertEqual(count, 0)

    def test_collided_and_error_with_model_preserve_observation_and_confirmed_track(self):
        from types import SimpleNamespace
        for state in ("collided", "error"):
            with self.subTest(state=state):
                manager = self.make_manager()
                observation = MODULE.Observation(1000, 0, 100)
                manager.observations["xiaomotuo"] = observation
                manager._build_scan(1)
                packet, _count = manager._build_scan(2)
                track_id = json.loads(packet)["tracks"][0]["track_id"]
                manager.on_target_status(SimpleNamespace(data=json.dumps({
                    "state": state, "model": "xiaomotuo", "error": "模型仍存在",
                })))
                self.assertIs(manager.observations["xiaomotuo"], observation)
                packet, count = manager._build_scan(3)
                self.assertEqual(count, 1)
                track = json.loads(packet)["tracks"][0]
                self.assertEqual(track["track_id"], track_id)
                self.assertEqual(track["state"], "confirmed")

    def test_stopping_target_ignores_late_trajectory_and_dynamic_poses(self):
        from types import SimpleNamespace
        manager = self.make_manager()
        manager.observations["xiaomotuo"] = MODULE.Observation(1000, 0, 100)
        manager._build_scan(1)
        manager._build_scan(2)
        manager.on_target_status(SimpleNamespace(data=json.dumps({
            "state": "stopping", "model": "xiaomotuo",
        })))
        self.assertNotIn("xiaomotuo", manager.observations)
        manager.on_target_pose(SimpleNamespace(data="POSE xiaomotuo 1100 0 100 35 0"))
        manager.on_poses(SimpleNamespace(pose=[SimpleNamespace(
            name="xiaomotuo", position=SimpleNamespace(x=1200, y=0, z=100),
        )]))
        self.assertNotIn("xiaomotuo", manager.observations)
        packet, count = manager._build_scan(3)
        self.assertEqual(count, 1)
        self.assertEqual(json.loads(packet)["tracks"][0]["state"], "coasting")

    def test_switching_target_ignores_late_pose_from_deleted_model(self):
        manager = self.make_manager()
        manager.observations["xiaobianfu"] = MODULE.Observation(1000, 0, 100)
        manager.on_target_status(type("Message", (), {"data": json.dumps({"state": "starting", "model": "xiaomotuo"})})())
        manager.on_target_pose(type("Message", (), {"data": "POSE xiaobianfu 2000 0 100 18 0"})())
        manager.on_target_pose(type("Message", (), {"data": "POSE xiaomotuo 1000 0 100 35 0"})())
        self.assertNotIn("xiaobianfu", manager.observations)
        self.assertIn("xiaomotuo", manager.observations)

    def test_group_status_keeps_each_active_target_and_removes_old_group(self):
        from types import SimpleNamespace
        manager = self.make_manager()
        manager.observations.update({
            "xiaobianfu": MODULE.Observation(1000, 0, 100),
            "xiaomotuo": MODULE.Observation(900, 0, 100),
            "xiaomotuo_2": MODULE.Observation(900, 20, 110),
            "xiaomotuo_3": MODULE.Observation(900, 40, 120),
        })
        manager.on_target_status(SimpleNamespace(data=json.dumps({
            "state": "running",
            "target_models": ["xiaomotuo", "xiaomotuo_2", "xiaomotuo_3"],
        })))
        self.assertEqual(
            set(manager.observations),
            {"xiaomotuo", "xiaomotuo_2", "xiaomotuo_3"},
        )
        manager.on_target_pose(SimpleNamespace(
            data="POSE xiaomotuo_2 910 20 110 35 0"
        ))
        self.assertEqual(manager.observations["xiaomotuo_2"].x, 910)
        manager.on_target_pose(SimpleNamespace(
            data="POSE xiaobianfu 800 0 100 18 0"
        ))
        self.assertNotIn("xiaobianfu", manager.observations)

    def test_group_status_can_keep_collided_member_while_others_run(self):
        from types import SimpleNamespace
        manager = self.make_manager()
        manager.on_target_status(SimpleNamespace(data=json.dumps({
            "state": "partial",
            "targets": [
                {"entity_name": "xiaobianfu", "state": "running"},
                {"entity_name": "xiaobianfu_2", "state": "collided"},
                {"entity_name": "xiaobianfu_3", "state": "stopping"},
            ],
        })))
        self.assertEqual(
            manager.active_targets, {"xiaobianfu", "xiaobianfu_2"}
        )

        manager.observations.update({
            "xiaobianfu": MODULE.Observation(1000, 0, 100),
            "xiaobianfu_2": MODULE.Observation(1000, 20, 100),
        })
        manager.on_target_status(SimpleNamespace(data=json.dumps({
            "state": "stopping",
            "target_models": ["xiaobianfu", "xiaobianfu_2"],
            "targets": [
                {"entity_name": "xiaobianfu", "state": "running"},
                {"entity_name": "xiaobianfu_2", "state": "collided"},
            ],
        })))
        self.assertEqual(manager.active_targets, set())
        self.assertNotIn("xiaobianfu", manager.observations)
        self.assertNotIn("xiaobianfu_2", manager.observations)

    def test_crashing_keeps_observation_and_destroyed_coasts_then_drops_track(self):
        from types import SimpleNamespace
        manager = self.make_manager()
        manager.on_target_status(SimpleNamespace(data=json.dumps({
            "state": "running",
            "target_models": ["xiaobianfu", "xiaobianfu_2"],
            "targets": [
                {"entity_name": "xiaobianfu", "state": "running"},
                {"entity_name": "xiaobianfu_2", "state": "crashing"},
            ],
        })))
        self.assertEqual(manager.active_targets, {"xiaobianfu", "xiaobianfu_2"})
        manager.on_target_pose(SimpleNamespace(data="POSE xiaobianfu_2 1000 0 80 18 0"))
        self.assertIn("xiaobianfu_2", manager.observations)
        # 建立已确认航迹（需2次命中）
        manager._build_scan(1.0)
        manager._build_scan(2.0)
        self.assertIn("xiaobianfu_2", manager.tracks)
        self.assertGreaterEqual(manager.tracks["xiaobianfu_2"].hits, 2)

        # 触地销毁后从 active_targets 与 observations 移除，航迹 coasting 3 次后消批
        manager.on_target_status(SimpleNamespace(data=json.dumps({
            "state": "running",
            "target_models": ["xiaobianfu"],
            "targets": [
                {"entity_name": "xiaobianfu", "state": "running"},
                {"entity_name": "xiaobianfu_2", "state": "destroyed"},
            ],
        })))
        self.assertNotIn("xiaobianfu_2", manager.observations)
        for scan_t in (3.0, 4.0, 5.0):
            packet, _ = manager._build_scan(scan_t)
            data = json.loads(packet.decode())
            self.assertEqual(len(data["tracks"]), 1)
            self.assertEqual(data["tracks"][0]["state"], "coasting")
        packet, count = manager._build_scan(6.0)
        self.assertEqual(count, 0)
        self.assertNotIn("xiaobianfu_2", manager.tracks)

    def test_idle_target_ignores_late_dynamic_pose(self):
        from types import SimpleNamespace
        manager = self.make_manager()
        manager.on_target_status(SimpleNamespace(data='{"state":"idle"}'))
        manager.on_poses(SimpleNamespace(pose=[SimpleNamespace(name="xiaomotuo", position=SimpleNamespace(x=100, y=0, z=100))]))
        self.assertNotIn("xiaomotuo", manager.observations)

    def test_target_bad_status_preserves_current_observation(self):
        manager = self.make_manager()
        manager.observations["xiaomotuo"] = MODULE.Observation(100, 0, 100)
        for data in ("无效", "[]", '{"state":"unknown"}'):
            manager.on_target_status(type("Message", (), {"data": data})())
        self.assertIn("xiaomotuo", manager.observations)

    def test_udp_route_failure_stops_scan_but_keeps_manager_available(self):
        manager = self.make_manager()
        manager.lock = threading.Lock()
        manager.running = True
        manager.station = ("192.168.1.100", 7790)
        manager.pending = [(1.0, b"queued", 1)]
        manager.tracks = {"xiaobianfu": MODULE.Track(1)}
        manager.socket = type(
            "FailingSocket",
            (),
            {"sendto": lambda _self, _packet, _station: (_ for _ in ()).throw(
                OSError(101, "Network is unreachable")
            )},
        )()
        statuses = []
        manager.publish_status = lambda *args: statuses.append(args)

        self.assertFalse(
            manager._send_packet(b"scan", 1, ("192.168.1.100", 7790))
        )
        self.assertFalse(manager.running)
        self.assertIsNone(manager.station)
        self.assertEqual(manager.pending, [])
        self.assertEqual(manager.tracks, {})
        self.assertEqual(statuses[0][0], "error")
        self.assertIn("已自动停止发送", statuses[0][1])


if __name__ == "__main__":
    unittest.main()
