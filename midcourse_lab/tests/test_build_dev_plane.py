#!/usr/bin/env python3
"""快速 plane 开发镜像构建脚本的无 Docker 回归测试。"""

from __future__ import annotations

import argparse
from contextlib import redirect_stdout
import importlib.util
from io import StringIO
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "scripts" / "build_dev_plane.py"
SPEC = importlib.util.spec_from_file_location("build_dev_plane", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
build_dev_plane = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(build_dev_plane)


IMAGES = """; 保留这条注释与非 plane 引用\n[images]\nzenoh_router = midcourse-lab/zenoh-router:release-base\nsimulator = midcourse-lab/simulator:release-base\nradar_bridge = midcourse-lab/radar-bridge:release-base\nplane = midcourse-lab/plane:release-base\ncontrol_api = midcourse-lab/control-api:release-base\nconsole_web = midcourse-lab/console-web:release-base\n"""


class BuildDevPlaneTest(unittest.TestCase):
    def make_workspace(self, directory: Path) -> None:
        for relative in (
            "services/flight/Dockerfile",
            "sources/algorithm/midcourse_alg/CMakeLists.txt",
            "sources/onboard/CMakeLists.txt",
            "sources/common/common_include/algorithm/midcourse_alg.h",
        ):
            path = directory / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("placeholder\n", encoding="utf-8")
        (directory / "sources/thirdparty/common").mkdir(parents=True)
        config = directory / "config/images.ini"
        config.parent.mkdir(parents=True, exist_ok=True)
        config.write_text(IMAGES, encoding="utf-8")

    @staticmethod
    def args(**overrides: object) -> argparse.Namespace:
        values: dict[str, object] = {"tag": "dev-case-01", "jobs": 2, "dry_run": False}
        values.update(overrides)
        return argparse.Namespace(**values)

    def test_positive_jobs_rejects_zero(self) -> None:
        with self.assertRaisesRegex(argparse.ArgumentTypeError, "大于或等于 1"):
            build_dev_plane.positive_jobs("0")

    def test_missing_filesystem_input_is_reported_before_docker(self) -> None:
        with mock.patch.object(Path, "exists", return_value=False):
            with self.assertRaisesRegex(build_dev_plane.DevBuildError, "快速构建输入不完整"):
                build_dev_plane.require_build_inputs(Path("/mock/midcourse_lab"))

    def test_dry_run_emits_plane_only_command_without_docker_or_config_change(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            workspace = Path(temporary)
            self.make_workspace(workspace)
            config = workspace / "config/images.ini"
            original = config.read_text(encoding="utf-8")
            output = StringIO()
            with mock.patch.object(build_dev_plane.shutil, "which", side_effect=AssertionError("不应查找 Docker")), \
                 redirect_stdout(output):
                reference = build_dev_plane.build_plane(self.args(dry_run=True), root=workspace)

            self.assertEqual(reference, "midcourse-lab/plane:dev-case-01")
            self.assertIn("--target plane", output.getvalue())
            self.assertNotIn("simulator", output.getvalue())
            self.assertEqual(config.read_text(encoding="utf-8"), original)

    def test_success_build_updates_only_plane_reference(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            workspace = Path(temporary)
            self.make_workspace(workspace)
            calls: list[list[str]] = []

            def fake_run(command: list[str], **_: object) -> subprocess.CompletedProcess[bytes]:
                calls.append(command)
                if command[1:3] == ["image", "inspect"]:
                    return subprocess.CompletedProcess(command, 1)
                return subprocess.CompletedProcess(command, 0)

            with mock.patch.object(build_dev_plane.shutil, "which", return_value="/usr/bin/docker"), \
                 mock.patch.object(build_dev_plane.subprocess, "run", side_effect=fake_run):
                reference = build_dev_plane.build_plane(self.args(), root=workspace)

            self.assertEqual(reference, "midcourse-lab/plane:dev-case-01")
            self.assertEqual(calls[0], ["/usr/bin/docker", "image", "inspect", reference])
            self.assertIn("--target", calls[1])
            self.assertEqual(calls[1][calls[1].index("--target") + 1], "plane")
            self.assertNotIn("simulator", calls[1])
            updated = (workspace / "config/images.ini").read_text(encoding="utf-8")
            self.assertIn("; 保留这条注释与非 plane 引用", updated)
            self.assertIn("plane = midcourse-lab/plane:dev-case-01", updated)
            self.assertIn("simulator = midcourse-lab/simulator:release-base", updated)
            self.assertIn("radar_bridge = midcourse-lab/radar-bridge:release-base", updated)

    def test_imported_baseline_cache_is_passed_to_docker_build(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            workspace = Path(temporary)
            self.make_workspace(workspace)
            cache_reference = "midcourse-lab/plane-builder-cache:release-base"
            (workspace / "config/development.ini").write_text(
                "[plane_build]\ncache_from = " + cache_reference + "\n",
                encoding="utf-8",
            )
            calls: list[list[str]] = []

            def fake_run(command: list[str], **_: object) -> subprocess.CompletedProcess[bytes]:
                calls.append(command)
                if command[1:3] == ["image", "inspect"] and command[-1] == cache_reference:
                    return subprocess.CompletedProcess(command, 0)
                if command[1:3] == ["image", "inspect"]:
                    return subprocess.CompletedProcess(command, 1)
                return subprocess.CompletedProcess(command, 0)

            with mock.patch.object(build_dev_plane.shutil, "which", return_value="/usr/bin/docker"), \
                 mock.patch.object(build_dev_plane.subprocess, "run", side_effect=fake_run):
                build_dev_plane.build_plane(self.args(), root=workspace)

            self.assertEqual(calls[0], ["/usr/bin/docker", "image", "inspect", cache_reference])
            self.assertIn("--cache-from", calls[2])
            self.assertEqual(calls[2][calls[2].index("--cache-from") + 1], cache_reference)

    def test_existing_explicit_tag_is_not_overwritten(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            workspace = Path(temporary)
            self.make_workspace(workspace)
            with mock.patch.object(build_dev_plane.shutil, "which", return_value="/usr/bin/docker"), \
                 mock.patch.object(
                     build_dev_plane.subprocess,
                     "run",
                     return_value=subprocess.CompletedProcess([], 0),
                 ) as run:
                with self.assertRaisesRegex(build_dev_plane.DevBuildError, "拒绝覆盖"):
                    build_dev_plane.build_plane(self.args(), root=workspace)
            run.assert_called_once()

    def test_invalid_tag_is_rejected(self) -> None:
        with self.assertRaisesRegex(build_dev_plane.DevBuildError, "必须以 dev-"):
            build_dev_plane.validate_tag("release-20261103")


if __name__ == "__main__":
    unittest.main()
