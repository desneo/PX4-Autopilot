#!/usr/bin/env python3
"""发布构建脚本的无 Docker 参数回归测试。"""

from __future__ import annotations

import hashlib
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import tarfile
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "scripts" / "build_release.py"
SPEC = importlib.util.spec_from_file_location("build_release", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
build_release = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(build_release)


class BuildReleaseTest(unittest.TestCase):
    @staticmethod
    def write_image_archive(path: Path, reference: str) -> None:
        manifest = json.dumps([{"Config": "config.json", "RepoTags": [reference], "Layers": []}]).encode("utf-8")
        with tarfile.open(path, "w") as archive:
            info = tarfile.TarInfo("manifest.json")
            info.size = len(manifest)
            archive.addfile(info, fileobj=io.BytesIO(manifest))

    def test_prepare_zenoh_context_downloads_and_verifies_archive(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source_dockerfile = root / "services/zenoh_router/Dockerfile"
            source_dockerfile.parent.mkdir(parents=True)
            source_dockerfile.write_text("FROM ubuntu:22.04\n", encoding="utf-8")
            release_context = root / "release"
            release_context.mkdir()
            archive_data = b"checked zenoh archive"

            def fake_run(command: list[str], **_: object) -> None:
                Path(command[command.index("--output") + 1]).write_bytes(archive_data)

            with mock.patch.object(build_release, "ROOT", root), \
                 mock.patch.object(build_release.shutil, "which", return_value="/usr/bin/curl"), \
                 mock.patch.object(build_release, "run", side_effect=fake_run), \
                 mock.patch.object(build_release, "ZENOH_ARCHIVE_SHA256", hashlib.sha256(archive_data).hexdigest()):
                context = build_release.prepare_zenoh_context(release_context)

            self.assertEqual(context, release_context / "lab/services/zenoh_router")
            self.assertEqual((context / "Dockerfile").read_text(encoding="utf-8"), "FROM ubuntu:22.04\n")
            self.assertEqual((context / "zenoh.zip").read_bytes(), archive_data)

    def test_prepare_zenoh_context_rejects_bad_checksum(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source_dockerfile = root / "services/zenoh_router/Dockerfile"
            source_dockerfile.parent.mkdir(parents=True)
            source_dockerfile.write_text("FROM ubuntu:22.04\n", encoding="utf-8")
            release_context = root / "release"
            release_context.mkdir()

            def fake_run(command: list[str], **_: object) -> None:
                Path(command[command.index("--output") + 1]).write_bytes(b"untrusted")

            with mock.patch.object(build_release, "ROOT", root), \
                 mock.patch.object(build_release.shutil, "which", return_value="/usr/bin/curl"), \
                 mock.patch.object(build_release, "run", side_effect=fake_run):
                with self.assertRaisesRegex(RuntimeError, "归档校验失败"):
                    build_release.prepare_zenoh_context(release_context)

    def test_incremental_release_reuses_verified_archives_and_builds_only_changed_service(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            images = root / "images"
            images.mkdir()
            config = root / "config"
            config.mkdir()
            old_references = {key: f"{repository}:release-old" for key, repository in build_release.IMAGE_KEYS.items()}
            entries = []
            for key, reference in old_references.items():
                archive = images / f"{key}-old.tar"
                self.write_image_archive(archive, reference)
                entries.append({
                    "archive": f"images/{archive.name}",
                    "sha256": hashlib.sha256(archive.read_bytes()).hexdigest(),
                    "reference": reference,
                })
            (images / "manifest.json").write_text(json.dumps({"images": entries}), encoding="utf-8")
            (config / "images.ini").write_text(
                "[images]\n" + "".join(f"{key} = {reference}\n" for key, reference in old_references.items()),
                encoding="utf-8",
            )
            px4 = root / "PX4-Autopilot"
            (px4 / "scenarios/02_rocket_two_axis_pod").mkdir(parents=True)
            (px4 / "scenarios/02_rocket_two_axis_pod/start.sh").write_text("#!/bin/bash\n", encoding="utf-8")
            assets = root / "px4-gazebo-assets"
            (assets / "worlds").mkdir(parents=True)
            args = build_release.argparse.Namespace(
                px4_dir=px4,
                assets_root=assets,
                version="incremental",
                jobs=2,
                reuse_current_image=["zenoh_router", "simulator", "radar_bridge", "plane", "console_web"],
                export_plane_build_cache=False,
            )
            commands: list[list[str]] = []

            def fake_run(command: list[str], **_: object) -> None:
                commands.append(command)
                if command[1] == "save":
                    output = Path(command[command.index("--output") + 1])
                    self.write_image_archive(output, command[-1])

            with mock.patch.object(build_release, "ROOT", root), \
                 mock.patch.object(build_release, "parse_args", return_value=args), \
                 mock.patch.object(build_release.platform, "machine", return_value="x86_64"), \
                 mock.patch.object(build_release.shutil, "which", return_value="/usr/bin/docker"), \
                 mock.patch.object(build_release, "copy_simulator_context", side_effect=AssertionError("不应复制仿真上下文")), \
                 mock.patch.object(build_release, "prepare_zenoh_context", side_effect=AssertionError("不应下载 Zenoh")), \
                 mock.patch.object(build_release, "run", side_effect=fake_run):
                self.assertEqual(build_release.main(), 0)

            build_commands = [command for command in commands if command[1] == "build"]
            self.assertEqual(len(build_commands), 1)
            self.assertEqual(build_commands[0][-2:], ["services/control_api/Dockerfile", "services/control_api"])
            manifest = json.loads((images / "manifest.json").read_text(encoding="utf-8"))
            by_reference = {entry["reference"]: entry for entry in manifest["images"]}
            self.assertIn("midcourse-lab/control-api:release-incremental", by_reference)
            self.assertIn(old_references["simulator"], by_reference)


if __name__ == "__main__":
    unittest.main()
