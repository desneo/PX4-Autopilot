#!/usr/bin/env python3
"""单机试验台配置契约回归。"""

from __future__ import annotations

import copy
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "scripts" / "labctl.py"
SPEC = importlib.util.spec_from_file_location("labctl", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
labctl = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(labctl)


def example_config() -> dict[str, object]:
    return {
        "target": {
            "host_name": "midcourse-host",
            "install_dir": "/opt/midcourse-lab",
            "web_bind": "127.0.0.1",
            "web_port": 8080,
            "api_port": 8081,
        },
        "simulator": {
            "scenario": "rocket_two_axis_pod",
            "aircraft_count": 1,
            "mavlink_udp_base_port": 14280,
            "control_port": 8082,
            "headless": True,
        },
        "radar": {
            "udp_bind": "127.0.0.1",
            "udp_port": 7790,
            "scan_hz": 2,
            "required_history_frames": 20,
        },
        "zenoh": {"listen_port": 7447},
    }


class LabctlConfigTest(unittest.TestCase):
    def test_compose_runtime_mounts_are_relative_to_project_directory(self) -> None:
        compose_text = (ROOT / "compose" / "compose.yaml").read_text(encoding="utf-8")

        self.assertNotIn("../runtime", compose_text)
        self.assertIn("./runtime/plane-uav1.conf:/opt/plane/config/plane.conf:ro", compose_text)
        self.assertIn("./runtime/algorithm:/opt/plane/algorithm-overlay:ro", compose_text)
        self.assertNotIn("runtime: nvidia", compose_text)
        self.assertNotIn("gpus: all", compose_text)
        self.assertNotIn("NVIDIA_VISIBLE_DEVICES", compose_text)
        self.assertNotIn("NVIDIA_DRIVER_CAPABILITIES", compose_text)
        self.assertIn('user: "${CONTROL_API_UID}:${CONTROL_API_GID}"', compose_text)
        self.assertIn("WEB_PORT: ${WEB_PORT}", compose_text)
        self.assertIn("API_PORT: ${API_PORT}", compose_text)
        self.assertNotIn("MIDCOURSE_WEB_PORT", compose_text)
        self.assertNotIn("MIDCOURSE_API_URL", compose_text)
        wsl_compose_text = (ROOT / "compose" / "compose.wsl.yaml").read_text(encoding="utf-8")
        self.assertIn("/dev/dxg:/dev/dxg", wsl_compose_text)
        self.assertIn("/usr/lib/wsl:/usr/lib/wsl:ro", wsl_compose_text)
        self.assertIn("LD_LIBRARY_PATH: /usr/lib/wsl/lib", wsl_compose_text)

    def test_plane_entrypoint_prefers_optional_algorithm_overlay(self) -> None:
        entrypoint = (ROOT / "services" / "flight" / "plane-entrypoint.sh").read_text(encoding="utf-8")

        self.assertIn("/opt/plane/algorithm-overlay/libmidcourse_alg.so", entrypoint)
        self.assertIn('LD_LIBRARY_PATH="/opt/plane/algorithm-overlay', entrypoint)
        self.assertIn("exec ./plane", entrypoint)

    def test_compose_adds_wsl_override_only_on_wsl(self) -> None:
        with mock.patch.object(labctl.shutil, "which", return_value="docker"), \
                mock.patch.object(labctl, "running_in_wsl", return_value=True), \
                mock.patch.object(labctl.subprocess, "run", return_value=mock.Mock(returncode=0)) as run:
            labctl.compose(["config", "--quiet"])
        command = run.call_args.args[0]
        self.assertIn(str(labctl.WSL_COMPOSE_FILE), command)

    def test_compose_skips_wsl_override_on_native_linux(self) -> None:
        with mock.patch.object(labctl.shutil, "which", return_value="docker"), \
                mock.patch.object(labctl, "running_in_wsl", return_value=False), \
                mock.patch.object(labctl.subprocess, "run", return_value=mock.Mock(returncode=0)) as run:
            labctl.compose(["config", "--quiet"])
        command = run.call_args.args[0]
        self.assertNotIn(str(labctl.WSL_COMPOSE_FILE), command)

    def test_cold_start_removes_stale_runtime_state(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runtime = Path(temporary)
            for name in labctl.COLD_START_STATE_FILES:
                (runtime / name).write_text("{}\n", encoding="utf-8")
            result = mock.Mock(returncode=0, stdout="")
            with mock.patch.object(labctl, "RUNTIME_DIR", runtime), \
                    mock.patch.object(labctl.shutil, "which", return_value="docker"), \
                    mock.patch.object(labctl.subprocess, "run", return_value=result):
                labctl.reset_cold_start_state()

            for name in labctl.COLD_START_STATE_FILES:
                self.assertFalse((runtime / name).exists())

    def test_running_stack_preserves_runtime_state(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            runtime = Path(temporary)
            mission = runtime / "mission.json"
            mission.write_text('{"state":"running"}\n', encoding="utf-8")
            result = mock.Mock(returncode=0, stdout="container-id\n")
            with mock.patch.object(labctl, "RUNTIME_DIR", runtime), \
                    mock.patch.object(labctl.shutil, "which", return_value="docker"), \
                    mock.patch.object(labctl.subprocess, "run", return_value=result):
                labctl.reset_cold_start_state()

            self.assertTrue(mission.exists())

    def test_rendered_configuration_is_local_only(self) -> None:
        values = labctl.validate_config(example_config())

        with mock.patch.object(labctl.os, "getuid", return_value=1000), \
                mock.patch.object(labctl.os, "getgid", return_value=1000):
            env = labctl.render_env(values)
        plane_config = labctl.render_plane_config(values)
        topology = labctl.render_topology(values)

        self.assertIn("ZENOH_ENDPOINT=tcp/127.0.0.1:7447", env)
        self.assertIn("SIMULATOR_MAVLINK_BASE_PORT=14280", env)
        self.assertIn("UAV1_MAVLINK_URL=udpin://127.0.0.1:14030", env)
        self.assertNotIn("UAV1_MAVLINK_URL=udpout://127.0.0.1:14280", env)
        self.assertIn("CONTROL_API_UID=1000", env)
        self.assertIn("CONTROL_API_GID=1000", env)
        self.assertIn("udp_url = udpin://127.0.0.1:14030", plane_config)
        self.assertNotIn("udp_url = udpout://127.0.0.1:14280", plane_config)
        self.assertEqual(topology["aircraft"][0]["mavlink"], "udpin://127.0.0.1:14030")
        self.assertIn("serial_device =", plane_config)
        self.assertNotIn("192.168.1.", plane_config)

    def test_rejects_external_radar_endpoint(self) -> None:
        config = copy.deepcopy(example_config())
        config["radar"]["udp_bind"] = "0.0.0.0"

        with self.assertRaisesRegex(labctl.LabError, "仿真雷达不可对外暴露"):
            labctl.validate_config(config)

    def test_rejects_duplicate_ports(self) -> None:
        config = copy.deepcopy(example_config())
        config["target"]["api_port"] = 7790

        with self.assertRaisesRegex(labctl.LabError, "端口必须互不重复"):
            labctl.validate_config(config)

    def test_rejects_service_port_using_plane_mavlink_listener(self) -> None:
        config = copy.deepcopy(example_config())
        config["target"]["api_port"] = 14030

        with self.assertRaisesRegex(labctl.LabError, "端口必须互不重复"):
            labctl.validate_config(config)

    def test_rejects_unsupported_aircraft_count(self) -> None:
        config = copy.deepcopy(example_config())
        config["simulator"]["aircraft_count"] = 2

        with self.assertRaisesRegex(labctl.LabError, "aircraft_count"):
            labctl.validate_config(config)

    def test_rejects_radar_rate_not_supported_by_scene(self) -> None:
        config = copy.deepcopy(example_config())
        config["radar"]["scan_hz"] = 20

        with self.assertRaisesRegex(labctl.LabError, "scan_hz"):
            labctl.validate_config(config)

    def test_rejects_scene_mavlink_port_override(self) -> None:
        config = copy.deepcopy(example_config())
        config["simulator"]["mavlink_udp_base_port"] = 14580

        with self.assertRaisesRegex(labctl.LabError, "mavlink_udp_base_port"):
            labctl.validate_config(config)


if __name__ == "__main__":
    unittest.main()
