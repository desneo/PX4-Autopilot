#!/usr/bin/env python3
"""plane 一键重集成脚本的回归测试。"""

from __future__ import annotations

import argparse
import importlib.util
from pathlib import Path
import sys
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "scripts/reintegrate_plane.py"
SPEC = importlib.util.spec_from_file_location("reintegrate_plane", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
reintegrate_plane = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = reintegrate_plane
SPEC.loader.exec_module(reintegrate_plane)


def arguments(*, dry_run: bool = False) -> argparse.Namespace:
    return argparse.Namespace(
        tag="dev-test-001",
        jobs=2,
        api_url="http://127.0.0.1:8081",
        stop_timeout=20,
        dry_run=dry_run,
    )


class ReintegratePlaneTest(unittest.TestCase):
    @mock.patch.object(reintegrate_plane, "stop_active_task")
    @mock.patch.object(reintegrate_plane, "run")
    def test_builds_then_uses_compose_up_without_down(self, run: mock.Mock, stop: mock.Mock) -> None:
        reintegrate_plane.reintegrate(arguments())

        stop.assert_called_once()
        commands = [call.args[0] for call in run.call_args_list]
        self.assertIn("build_dev_plane.py", commands[0][1])
        self.assertTrue(commands[1][1].endswith("labctl.py"))
        self.assertEqual(commands[1][2], "up")
        self.assertEqual(commands[2][2], "status")
        self.assertFalse(any("down" in command for command in commands))

    @mock.patch.object(reintegrate_plane, "stop_active_task")
    @mock.patch.object(reintegrate_plane, "run")
    def test_dry_run_does_not_touch_runtime(self, run: mock.Mock, stop: mock.Mock) -> None:
        reintegrate_plane.reintegrate(arguments(dry_run=True))

        stop.assert_not_called()
        self.assertEqual(len(run.call_args_list), 1)
        self.assertIn("--dry-run", run.call_args.args[0])

    @mock.patch.object(reintegrate_plane.time, "sleep")
    @mock.patch.object(reintegrate_plane, "api_request")
    def test_active_task_is_stopped_with_visible_poll(self, request: mock.Mock, sleep: mock.Mock) -> None:
        request.side_effect = [
            {"task": {"state": "running"}},
            {"accepted": True},
            {"task": {"state": "preparing"}},
            {"task": {"state": "stopped"}},
        ]

        reintegrate_plane.stop_active_task("http://127.0.0.1:8081", 20)

        self.assertEqual(request.call_args_list[1].args[1], "/api/v1/actions/stop_task")
        self.assertEqual(request.call_args_list[1].kwargs["method"], "POST")
        sleep.assert_called_once_with(1)


if __name__ == "__main__":
    unittest.main()
