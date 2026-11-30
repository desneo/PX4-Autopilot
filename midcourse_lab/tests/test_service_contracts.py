#!/usr/bin/env python3
"""桥接与控制服务的无 Docker 回归测试。"""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import tempfile
import threading
import time
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]


def load_module(name: str, relative_path: str):
    spec = importlib.util.spec_from_file_location(name, ROOT / relative_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


bridge = load_module("midcourse_lab_radar_bridge", "services/radar_bridge/bridge.py")
control_api = load_module("midcourse_lab_control_api", "services/control_api/app.py")
simulator_api = load_module("midcourse_lab_simulator_api", "services/simulator/simulator_api.py")


class RadarBridgeContractTest(unittest.TestCase):
    def make_bridge(self, runtime_dir: Path):
        return bridge.Bridge(SimpleNamespace(runtime_dir=runtime_dir))

    def test_counts_only_confirmed_target_with_strict_timestamp(self) -> None:
        payload = (
            b'{"type":"radar_tracks","timestamp_ms":1000,"scan_rate_hz":2,'
            b'"radar":{"latitude":32,"longitude":119,"altitude_msl_m":4},"tracks":['
            b'{"track_id":7,"state":"confirmed","classification":"small_target",'
            b'"latitude":32.01,"longitude":119.01,"altitude_msl_m":100},'
            b'{"track_id":8,"state":"confirmed","classification":"small_uav",'
            b'"latitude":32.02,"longitude":119.02,"altitude_msl_m":100}]}'
        )
        rate, radar, tracks = bridge.Bridge.extract_tracks(payload)
        self.assertEqual(rate, 2.0)
        self.assertEqual(radar["latitude"], 32.0)
        self.assertEqual(tracks, [("7", 1000, (32.01, 119.01, 100.0))])
        history = bridge.TrackHistory()
        history.accept(1000, 2000, tracks[0][2])
        history.accept(1001, 2001, tracks[0][2])
        history.accept(1001, 2002, tracks[0][2])
        self.assertEqual(history.received_history_frames, 1)
        self.assertEqual(len(history.trajectory), 1)

    def test_gcs_log_consumer_persists_only_diagnostics(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            subject = self.make_bridge(Path(temporary))
            self.assertFalse(subject.record_gcs_log("[info] 收到飞机状态"))
            self.assertEqual(subject.gcs_stats["last_log"], "等待 gcs_sim 启动")

            statistics = (
                "[info] 雷达接收统计: UDP数据报=24 radar_tracks有效扫描=20 "
                "无靶机输出扫描=2 已发布靶机=40"
            )
            self.assertTrue(subject.record_gcs_log(statistics))
            self.assertEqual(subject.gcs_stats["valid_scans"], 20)
            self.assertEqual(subject.gcs_stats["last_log"], statistics)

            warning = "[warn] 雷达扫描暂停转发: 尚未收到友机状态"
            self.assertTrue(subject.record_gcs_log(warning))
            self.assertEqual(subject.gcs_stats["last_log"], warning)

    def test_gcs_log_consumer_retains_real_vehicle_state_and_trajectory(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            subject = self.make_bridge(Path(temporary))
            message = (
                "[2026-11-04 04:00:00.000] [info] [1] main.cpp:379 收到飞机状态: "
                "planeId=uav1 fcLinkState=connected flightMode=Hold voltage_v=22.5 "
                "geoPos.latitude=32.0001 geoPos.longitude=119.0002 "
                "geoPos.height=31 geoPos.altitude=104"
            )
            self.assertTrue(subject.record_gcs_log(message))
            plane = subject.gcs_stats["plane"]
            self.assertEqual(plane["plane_id"], "uav1")
            self.assertEqual(plane["geo_position"]["altitude_msl_m"], 104.0)
            self.assertEqual(len(subject.plane_trajectory), 1)

    def test_gcs_log_consumer_retains_onboard_task_state(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            subject = self.make_bridge(Path(temporary))
            message = (
                "[2026-11-04 04:00:00.000] [info] [1] main.cpp:379 "
                "收到任务状态: taskId=midcourse-lab status=InProgress currentNode=Takeoff"
            )
            self.assertTrue(subject.record_gcs_log(message))
            self.assertEqual(
                subject.gcs_stats["task"],
                {"task_id": "midcourse-lab", "status": "InProgress", "current_node": "Takeoff", "received_unix_ms": mock.ANY},
            )

    def test_concurrent_status_writes_leave_a_readable_snapshot(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            subject = self.make_bridge(Path(temporary))
            start = threading.Event()
            errors: list[Exception] = []

            def write() -> None:
                try:
                    start.wait()
                    for _ in range(20):
                        subject.write_status()
                except Exception as error:  # pragma: no cover - assertion below verifies this stays empty.
                    errors.append(error)

            writers = [threading.Thread(target=write) for _ in range(4)]
            for writer in writers:
                writer.start()
            start.set()
            for writer in writers:
                writer.join()

            self.assertEqual(errors, [])
            self.assertTrue(subject.status_path.is_file())


class ControlApiContractTest(unittest.TestCase):
    def test_target_profile_accepts_only_supported_scene_capabilities(self) -> None:
        profile, error = control_api.normalize_target_profile(
            {
                "model": "xiaobianfu",
                "direction": "northeast_45",
                "speed_m_s": 20,
                "altitude_msl_m": 100,
                "distance_m": 2500,
            }
        )
        self.assertIsNone(error)
        self.assertEqual(profile["model"], "xiaobianfu")
        self.assertEqual(profile["speed_m_s"], 20.0)

        profile, error = control_api.normalize_target_profile(
            {**control_api.DEFAULT_TARGET_PROFILE, "speed_m_s": 31.0, "unexpected": True}
        )
        self.assertIsNone(profile)
        self.assertIn("不支持字段", error)

        profile, error = control_api.normalize_target_profile(
            {**control_api.DEFAULT_TARGET_PROFILE, "speed_m_s": True}
        )
        self.assertIsNone(profile)
        self.assertIn("必须是数值", error)

    def test_start_action_forwards_validated_target_profile_to_mission(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runtime = Path(temporary)
            (runtime / "topology.json").write_text(json.dumps({"required_history_frames": 20}), encoding="utf-8")
            service = control_api.Service(runtime, "http://127.0.0.1:8082", mock.MagicMock())
            service.mission.start = mock.MagicMock(return_value=(True, "已开始准备中制导闭环"))
            requested_profile = {
                "model": "xiaobianfu",
                "direction": "northeast_45",
                "speed_m_s": 20,
                "altitude_msl_m": 100,
                "distance_m": 2500,
            }

            status, payload = service.action("start_midcourse", {"target_profile": requested_profile})

            self.assertEqual(status, control_api.HTTPStatus.ACCEPTED)
            self.assertTrue(payload["ok"])
            service.mission.start.assert_called_once_with(20, {**requested_profile, "speed_m_s": 20.0, "altitude_msl_m": 100.0, "distance_m": 2500.0})

    def test_start_action_rejects_unknown_fields_before_starting_mission(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runtime = Path(temporary)
            (runtime / "topology.json").write_text(json.dumps({"required_history_frames": 20}), encoding="utf-8")
            service = control_api.Service(runtime, "http://127.0.0.1:8082", mock.MagicMock())
            service.mission.start = mock.MagicMock()

            status, payload = service.action("start_midcourse", {"target_profile": {}, "direct_gazebo": True})

            self.assertEqual(status, control_api.HTTPStatus.BAD_REQUEST)
            self.assertFalse(payload["ok"])
            service.mission.start.assert_not_called()

    def test_stop_cancels_preparation_and_prevents_stale_state_update(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            gcs = mock.MagicMock()
            gcs.run.return_value = (True, "机载停止确认")
            coordinator = control_api.MissionCoordinator(Path(temporary), mock.MagicMock(), gcs)
            coordinator.operation_id = 7
            coordinator.cancel_event = threading.Event()
            coordinator.worker = mock.MagicMock()
            coordinator.worker.is_alive.return_value = True
            coordinator.update("preparing", "等待雷达", target_profile=control_api.DEFAULT_TARGET_PROFILE)

            ok, _detail = coordinator.stop()

            self.assertTrue(ok)
            self.assertEqual(coordinator.state()["state"], "stopped")
            self.assertFalse(coordinator.update_for_operation(7, "running", "过期工作线程不得覆盖"))
            self.assertEqual(coordinator.state()["state"], "stopped")
            gcs.run.assert_called_once_with("stop_task")

    def test_startup_recovers_unresumable_preparing_state(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runtime = Path(temporary)
            (runtime / "mission.json").write_text(
                json.dumps(
                    {
                        "state": "preparing",
                        "detail": "阶段 4/6：真实雷达历史 15/20 帧",
                        "received_history_frames": 15,
                        "target_profile": control_api.DEFAULT_TARGET_PROFILE,
                    }
                ),
                encoding="utf-8",
            )

            coordinator = control_api.MissionCoordinator(runtime, mock.MagicMock(), mock.MagicMock())

            state = coordinator.state()
            self.assertEqual(state["state"], "idle")
            self.assertIn("上一轮准备流程已中断", state["detail"])
            self.assertNotIn("received_history_frames", state)
            self.assertEqual(state["target_profile"], control_api.DEFAULT_TARGET_PROFILE)

    def test_reset_cancels_mission_then_uses_simulator_control_api(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            simulator = mock.MagicMock()
            simulator.post.return_value = ({"ok": True, "detail": "场景重置已提交"}, None)
            gcs = mock.MagicMock()
            gcs.run.return_value = (True, "机载停止确认")
            coordinator = control_api.MissionCoordinator(Path(temporary), simulator, gcs)
            coordinator.update("running", "任务执行中", target_profile=control_api.DEFAULT_TARGET_PROFILE)

            ok, detail = coordinator.reset_scenario()

            self.assertTrue(ok)
            self.assertIn("场景重置", detail)
            self.assertEqual(coordinator.state()["state"], "idle")
            self.assertIsNone(coordinator.state()["target_profile"])
            gcs.run.assert_called_once_with("stop_task")
            simulator.post.assert_called_once_with("/api/v1/scenario/reset")

    def test_simulator_control_request_allows_wsl_reset_scheduling_delay(self) -> None:
        response = mock.MagicMock()
        response.read.return_value = b'{"ok": true}'
        response.__enter__.return_value = response
        with mock.patch.object(control_api, "urlopen", return_value=response) as urlopen:
            value, error = control_api.SimulatorClient("http://127.0.0.1:8082").status()

        self.assertIsNone(error)
        self.assertEqual(value, {"ok": True})
        self.assertEqual(
            urlopen.call_args.kwargs["timeout"],
            control_api.SIMULATOR_REQUEST_TIMEOUT_SECONDS,
        )
        self.assertGreaterEqual(control_api.SIMULATOR_REQUEST_TIMEOUT_SECONDS, 15)

    def test_radar_position_is_rendered_relative_to_real_radar_origin(self) -> None:
        position = control_api.radar_local_position(
            {"geo_position": {"latitude": 32.0001, "longitude": 119.0001}},
            {"latitude": 32.0, "longitude": 119.0},
        )
        assert position is not None
        self.assertGreater(position["north_m"], 10)
        self.assertGreater(position["east_m"], 9)

    def test_history_uses_the_best_real_track(self) -> None:
        frames, track_id = control_api.MissionCoordinator.eligible_history(
            {"targets": [{"track_id": "a", "received_history_frames": 3}, {"track_id": "b", "received_history_frames": 20}]}
        )
        self.assertEqual((frames, track_id), (20, "b"))

    def test_mission_reads_only_a_real_onboard_task_state(self) -> None:
        coordinator = control_api.MissionCoordinator(Path("/tmp/midcourse-test"), mock.MagicMock(), mock.MagicMock())
        self.assertIsNone(coordinator.task_state({"gcs": {"task": "invalid"}}))
        self.assertEqual(
            coordinator.task_state({"gcs": {"task": {"task_id": "midcourse-lab", "status": "InProgress"}}}),
            {"task_id": "midcourse-lab", "status": "InProgress"},
        )

    def test_mission_requires_fresh_connected_vehicle_state(self) -> None:
        coordinator = control_api.MissionCoordinator(Path("/tmp/midcourse-test"), mock.MagicMock(), mock.MagicMock())
        coordinator.gcs.plane_id = "uav1"
        now_ms = int(time.time() * 1000)
        ready, timestamp, detail = coordinator.fresh_plane_state(
            {"gcs": {"plane": {"plane_id": "uav1", "fc_link_state": "connected", "flight_mode": "Hold", "received_unix_ms": now_ms}}}
        )
        self.assertTrue(ready)
        self.assertEqual(timestamp, now_ms)
        self.assertIn("flightMode=Hold", detail)
        ready, _, detail = coordinator.fresh_plane_state(
            {"gcs": {"plane": {"plane_id": "uav1", "fc_link_state": "disconnected", "received_unix_ms": now_ms}}}
        )
        self.assertFalse(ready)
        self.assertIn("飞控链路状态", detail)

    def test_status_exposes_real_three_dimensional_trajectories(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runtime = Path(temporary)
            (runtime / "topology.json").write_text(
                json.dumps({"aircraft": [{"plane_id": "uav1", "mavlink": "udpin://127.0.0.1:14030"}], "required_history_frames": 20}),
                encoding="utf-8",
            )
            now_ms = int(time.time() * 1000)
            bridge_state = {
                "ingress": {"ready": True, "last_datagram_unix_ms": now_ms, "datagrams": 20, "scan_rate_hz": 2.0},
                "radar_position": {"latitude": 32.0, "longitude": 119.0, "altitude_msl_m": 80.0},
                "gcs": {
                    "valid_scans": 20,
                    "plane": {
                        "plane_id": "uav1", "fc_link_state": "connected", "flight_mode": "Hold",
                        "voltage_v": 22.5, "received_unix_ms": now_ms,
                        "geo_position": {"latitude": 32.0001, "longitude": 119.0001, "altitude_msl_m": 110.0},
                    },
                    "plane_trajectory": [
                        {"geo_position": {"latitude": 32.00005, "longitude": 119.00005, "altitude_msl_m": 100.0}},
                        {"geo_position": {"latitude": 32.0001, "longitude": 119.0001, "altitude_msl_m": 110.0}},
                    ],
                },
                "targets": [{
                    "track_id": "target-1", "received_history_frames": 20,
                    "geo_position": {"latitude": 32.0002, "longitude": 119.0002, "altitude_msl_m": 130.0},
                    "trajectory": [
                        {"geo_position": {"latitude": 32.00015, "longitude": 119.00015, "altitude_msl_m": 120.0}},
                        {"geo_position": {"latitude": 32.0002, "longitude": 119.0002, "altitude_msl_m": 130.0}},
                    ],
                }],
            }
            (runtime / "radar-bridge.json").write_text(json.dumps(bridge_state), encoding="utf-8")
            gcs = mock.MagicMock()
            gcs.available.return_value = True
            service = control_api.Service(runtime, "http://127.0.0.1:8082", gcs)
            profile = dict(control_api.DEFAULT_TARGET_PROFILE)
            service.simulator.status = mock.MagicMock(return_value=({"scenario": {"ready": True}, "target": {"profile": profile}}, None))

            status = service.build_status()

            aircraft = status["aircraft"][0]
            self.assertTrue(status["components"]["plane"]["ready"])
            self.assertEqual(aircraft["mavlink"], "udpin://127.0.0.1:14030")
            self.assertGreater(aircraft["position"]["north_m"], 10)
            self.assertEqual(aircraft["position"]["up_m"], 30.0)
            self.assertEqual(len(aircraft["trajectory"]), 2)
            self.assertEqual(status["targets"][0]["position"]["up_m"], 50.0)
            self.assertEqual(len(status["targets"][0]["trajectory"]), 2)
            self.assertEqual(status["target_profile"], profile)
            self.assertEqual(status["task"]["target_profile"], profile)

    def test_plane_log_is_incremental_and_uses_a_fixed_runtime_path(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runtime = Path(temporary)
            log_path = runtime / "logs" / "plane-uav1" / "plane.console.log"
            log_path.parent.mkdir(parents=True)
            log_path.write_text("plane startup\n[midcourse] planner active\n", encoding="utf-8")
            service = control_api.Service(runtime, "http://127.0.0.1:8082", mock.MagicMock())

            first = service.plane_log(0, 1024)
            second = service.plane_log(first["cursor"], 1024)

            self.assertTrue(first["available"])
            self.assertIn("[midcourse] planner active", first["text"])
            self.assertEqual(second["text"], "")


class SimulatorApiContractTest(unittest.TestCase):
    def test_target_profile_is_revalidated_at_simulator_boundary(self) -> None:
        profile, error = simulator_api.normalize_target_profile(
            {**simulator_api.DEFAULT_TARGET_PROFILE, "model": "xiaobianfu", "speed_m_s": 40.0}
        )
        self.assertIsNone(profile)
        self.assertIn("xiaobianfu", error)

    def test_simulator_maps_public_profile_to_existing_target_manager_fields(self) -> None:
        args = SimpleNamespace(px4_dir=Path("/tmp/px4"), assets_root=Path("/tmp/assets"))
        supervisor = simulator_api.ScenarioSupervisor(args)
        supervisor.ready = True
        supervisor.publish = mock.MagicMock(return_value=(True, "Gazebo Transport 命令已发布"))
        profile = {
            "model": "xiaobianfu",
            "direction": "northeast_45",
            "speed_m_s": 20.0,
            "altitude_msl_m": 120.0,
            "distance_m": 2500.0,
        }

        ok, _detail = supervisor.start_target(profile)

        self.assertTrue(ok)
        supervisor.publish.assert_called_once_with(
            simulator_api.TARGET_TOPIC,
            {"command": "start", "model": "xiaobianfu", "speed": 20.0, "altitude": 120.0,
             "distance": 2500.0, "direction": "northeast_45"},
        )
        self.assertEqual(supervisor.status()["target"], {"requested": True, "profile": profile})


if __name__ == "__main__":
    unittest.main()
