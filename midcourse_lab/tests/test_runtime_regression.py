#!/usr/bin/env python3
"""运行态验收脚本的无 Docker HTTP 契约测试。"""

from __future__ import annotations

from copy import deepcopy
from datetime import datetime, timezone
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "scripts" / "runtime_regression.py"
SPEC = importlib.util.spec_from_file_location("runtime_regression", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
runtime_regression = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = runtime_regression
SPEC.loader.exec_module(runtime_regression)


def ready_status(task_state: str = "idle") -> dict[str, object]:
    now = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
    return {
        "timestamp": now,
        "phase": "ready" if task_state == "idle" else task_state,
        "components": {
            "runtime": {"ready": True, "detail": "运行时拓扑已加载"},
            "simulator": {"ready": True, "detail": "PX4/Gazebo 已就绪"},
            "zenoh": {"ready": True, "detail": "已建立连接"},
            "radar": {"ready": True, "detail": "真实 UDP 数据报可用"},
            "plane": {"ready": False, "detail": "由准备流程探测"},
        },
        "actions": {
            "start_midcourse": True,
            "stop_task": True,
            "aircraft_command": True,
            "reset_scenario": True,
            "spawn_target": True,
            "reset_target": True,
            "radar_start": True,
            "radar_stop": True,
            "configure_radar": False,
        },
        "task": {
            "state": task_state,
            "detail": "等待一键启动" if task_state == "idle" else "中制导任务运行中",
            "required_history_frames": 20,
            "received_history_frames": 20 if task_state == "running" else 0,
            "track_id": "7" if task_state == "running" else None,
        },
        "radar": {"scan_hz": 2.0, "valid_scans": 20},
        "aircraft": [{"plane_id": "uav1", "mavlink": "udpin://127.0.0.1:14030", "state": "unprobed", "position": None}],
        "targets": [],
    }


class ApiState:
    def __init__(self, statuses: list[dict[str, object]]):
        self.statuses = statuses
        self.status_requests = 0
        self.start_requests = 0

    def next_status(self) -> dict[str, object]:
        index = min(self.status_requests, len(self.statuses) - 1)
        self.status_requests += 1
        return deepcopy(self.statuses[index])


class MockControlApi:
    def __init__(self, state: ApiState):
        self.state = state
        state_ref = state

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args: object) -> None:
                pass

            def send_json(self, status: HTTPStatus, payload: dict[str, object]) -> None:
                raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def do_GET(self) -> None:  # noqa: N802
                if self.path == "/api/v1/status":
                    self.send_json(HTTPStatus.OK, state_ref.next_status())
                else:
                    self.send_json(HTTPStatus.NOT_FOUND, {"error": "接口不存在"})

            def do_POST(self) -> None:  # noqa: N802
                if self.path == "/api/v1/actions/start_midcourse":
                    state_ref.start_requests += 1
                    self.send_json(HTTPStatus.ACCEPTED, {"ok": True, "detail": "已开始准备中制导闭环"})
                else:
                    self.send_json(HTTPStatus.NOT_FOUND, {"error": "接口不存在"})

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)

    @property
    def url(self) -> str:
        return f"http://127.0.0.1:{self.server.server_port}"

    def __enter__(self) -> "MockControlApi":
        self.thread.start()
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        self.server.shutdown()
        self.thread.join()
        self.server.server_close()


class RuntimeRegressionTest(unittest.TestCase):
    def make_args(self, api_url: str, output: Path, start_midcourse: bool = False):
        return runtime_regression.parse_args([
            "--api-url", api_url,
            "--output", str(output),
            "--timeout", "1",
            "--poll-interval", "0.01",
            "--http-timeout", "1",
            *( ["--start-midcourse"] if start_midcourse else [] ),
        ])

    def test_default_mode_is_read_only_and_writes_report(self) -> None:
        state = ApiState([ready_status()])
        with tempfile.TemporaryDirectory() as temporary, MockControlApi(state) as api:
            output = Path(temporary) / "read-only.json"
            with mock.patch.dict(os.environ, {"http_proxy": "http://127.0.0.1:1"}, clear=True):
                exit_code, report, written = runtime_regression.execute(self.make_args(api.url, output))
            self.assertEqual(exit_code, 0)
            self.assertEqual(written, output)
            self.assertEqual(state.status_requests, 1)
            self.assertEqual(state.start_requests, 0)
            self.assertEqual(report["outcome"], "passed")
            self.assertFalse(report["start_midcourse_triggered"])
            self.assertEqual(json.loads(output.read_text(encoding="utf-8"))["outcome"], "passed")

    def test_opt_in_starts_task_and_waits_for_running(self) -> None:
        state = ApiState([ready_status(), ready_status("preparing"), ready_status("running")])
        with tempfile.TemporaryDirectory() as temporary, MockControlApi(state) as api:
            output = Path(temporary) / "acceptance.json"
            exit_code, report, _ = runtime_regression.execute(self.make_args(api.url, output, start_midcourse=True))
            self.assertEqual(exit_code, 0)
            self.assertEqual(state.start_requests, 1)
            self.assertGreaterEqual(state.status_requests, 3)
            self.assertTrue(report["start_midcourse_triggered"])
            self.assertEqual(report["status"]["task"]["state"], "running")

    def test_rejects_incomplete_status_schema_without_posting(self) -> None:
        malformed = ready_status()
        del malformed["components"]["radar"]  # type: ignore[index]
        state = ApiState([malformed])
        with tempfile.TemporaryDirectory() as temporary, MockControlApi(state) as api:
            output = Path(temporary) / "failed.json"
            exit_code, report, _ = runtime_regression.execute(self.make_args(api.url, output, start_midcourse=True))
            self.assertNotEqual(exit_code, 0)
            self.assertEqual(state.start_requests, 0)
            self.assertFalse(report["schema_ok"])
            self.assertTrue(any("status.components.radar" in error for error in report["errors"]))

    def test_existing_failed_task_is_not_reported_as_ready(self) -> None:
        state = ApiState([ready_status("failed")])
        with tempfile.TemporaryDirectory() as temporary, MockControlApi(state) as api:
            output = Path(temporary) / "failed-task.json"
            exit_code, report, _ = runtime_regression.execute(self.make_args(api.url, output))
            self.assertNotEqual(exit_code, 0)
            self.assertFalse(report["ready"])
            self.assertEqual(state.start_requests, 0)
            self.assertIn("试验台尚未就绪", report["errors"][-1])


if __name__ == "__main__":
    unittest.main()
