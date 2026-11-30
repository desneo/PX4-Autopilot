#!/usr/bin/env python3
"""开发基线打包、校验与导入流程的无 Docker 回归测试。"""

from __future__ import annotations

import hashlib
import importlib.util
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import tarfile
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))


def load_module(name: str, filename: str):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / filename)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


workspace_bundle = load_module("package_development_workspace_for_baseline_test", "package_development_workspace.py")
baseline = load_module("development_baseline_for_baseline_test", "development_baseline.py")
baseline_init = load_module("init_development_baseline_for_baseline_test", "init_development_baseline.py")
offline_toolkit = load_module("offline_nvidia_toolkit_for_baseline_test", "offline_nvidia_toolkit.py")


def write_file(path: Path, contents: str = "") -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(contents, encoding="utf-8")


def digest(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_docker_archive(path: Path, reference: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    manifest = json.dumps([{"Config": "config.json", "RepoTags": [reference], "Layers": []}]).encode("utf-8")
    with tarfile.open(path, mode="w") as archive:
        info = tarfile.TarInfo("manifest.json")
        info.size = len(manifest)
        archive.addfile(info, io.BytesIO(manifest))


class DevelopmentBaselineTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary_directory.name)
        self.px4 = self.root / "PX4-Autopilot"
        self.assets = self.root / "px4-gazebo-assets"
        self.project = self.px4 / "midcourse_lab"
        self.images = self.project / "images"
        self.output = self.root / "baseline"
        write_file(self.px4 / "scenarios/02_rocket_two_axis_pod/start.sh", "#!/usr/bin/env bash\n")
        write_file(self.px4 / "src/main.cpp", "int main() {}\n")
        write_file(self.project / "sources/source-lock.ini", "[onboard]\ncommit = test\n")
        write_file(self.project / "sources/algorithm/midcourse_alg/CMakeLists.txt", "cmake_minimum_required(VERSION 3.20)\n")
        write_file(self.project / "sources/algorithm/midcourse_alg/src/algorithm.cpp", "int guidance() { return 1; }\n")
        write_file(self.project / "sources/onboard/CMakeLists.txt", "cmake_minimum_required(VERSION 3.20)\n")
        write_file(self.project / "sources/common/common_include/algorithm/midcourse_alg.h", "#pragma once\n")
        (self.project / "sources/thirdparty/common").mkdir(parents=True)
        write_file(self.project / "services/flight/Dockerfile", "FROM scratch\n")
        write_file(self.project / "scripts/labctl.py", "#!/usr/bin/env python3\n")
        write_file(self.project / "runtime/.gitkeep")
        write_file(self.assets / "worlds/test.sdf", "<sdf/>\n")
        (self.assets / "worlds" / "px4-source").symlink_to(self.px4 / "src/main.cpp")
        self.references = {
            key: f"{repository}:release-baseline"
            for key, repository in baseline.RUNTIME_IMAGE_KEYS.items()
        }
        lines = ["; 测试镜像引用", "[images]"]
        lines.extend(f"{key} = {reference}" for key, reference in self.references.items())
        write_file(self.project / "config/images.ini", "\n".join(lines) + "\n")
        write_file(self.project / "config/development.ini", "[plane_build]\ncache_from = stale-cache\n")
        write_file(
            self.project / "config/development-sources.ini",
            """[midcourse_alg]
path = sources/algorithm/midcourse_alg
remote = origin
remote_url = git@example.invalid:team/midcourse_alg.git
branch = main

[onboard]
path = sources/onboard
remote = origin
remote_url = user@host:/srv/onboard
upstream_url = git@example.invalid:team/onboard.git
branch = midcourse-lab/integration

[common]
path = sources/common
remote = origin
remote_url = user@host:/srv/common
upstream_url = git@example.invalid:team/common.git
branch = main
""",
        )
        entries = []
        for key, reference in self.references.items():
            archive = self.images / f"{key}.tar"
            write_docker_archive(archive, reference)
            entries.append(
                {"archive": f"images/{archive.name}", "sha256": digest(archive), "reference": reference}
            )
        write_file(self.images / "manifest.json", json.dumps({"version": "baseline", "images": entries}) + "\n")
        self.cache = self.root / "plane-builder.tar"
        self.cache_reference = "midcourse-lab/plane-builder-cache:release-baseline"
        write_docker_archive(self.cache, self.cache_reference)

        self.git_init(self.px4, "main")
        self.git_init(self.project / "sources/algorithm/midcourse_alg", "main")
        self.git_init(self.project / "sources/onboard", "midcourse-lab/integration")
        self.git_init(self.project / "sources/common", "main")
        self.git_init(self.assets, "main")

    def tearDown(self) -> None:
        self.temporary_directory.cleanup()

    @staticmethod
    def git_init(directory: Path, branch: str) -> None:
        subprocess.run(
            ["git", "-C", str(directory), "init", "--quiet", "--initial-branch", branch], check=True
        )
        subprocess.run(["git", "-C", str(directory), "config", "user.email", "test@example.invalid"], check=True)
        subprocess.run(["git", "-C", str(directory), "config", "user.name", "Test User"], check=True)
        subprocess.run(["git", "-C", str(directory), "add", "."], check=True)
        subprocess.run(["git", "-C", str(directory), "commit", "--quiet", "-m", "base"], check=True)

    def create_baseline(self, *, with_cache: bool = True) -> Path:
        return workspace_bundle.create_bundle(
            self.project,
            self.px4,
            self.assets,
            self.output,
            runtime_images_dir=self.images,
            plane_build_cache=self.cache if with_cache else None,
            plane_build_cache_reference=self.cache_reference if with_cache else None,
        )

    def test_bundle_contains_verified_runtime_images_and_optional_plane_cache(self) -> None:
        self.create_baseline()
        description = baseline.validate_baseline(self.output)

        self.assertEqual(len(description.images), 6)
        self.assertIsNotNone(description.cache)
        self.assertTrue((self.output / "development-baseline.ini").is_file())
        self.assertTrue((self.output / "midcourse_lab/images/manifest.json").is_file())
        self.assertEqual(
            (self.output / "midcourse_lab/config/development.ini").read_text(encoding="utf-8"),
            baseline.render_development_config(self.cache_reference),
        )
        rewritten = self.output / "px4-gazebo-assets/worlds/px4-source"
        self.assertTrue(rewritten.is_symlink())
        self.assertFalse(Path(rewritten.readlink()).is_absolute())
        self.assertEqual(rewritten.resolve(), self.output / "PX4-Autopilot/src/main.cpp")

    def test_invalid_runtime_manifest_is_rejected_before_output_is_created(self) -> None:
        manifest_path = self.images / "manifest.json"
        data = json.loads(manifest_path.read_text(encoding="utf-8"))
        data["images"][0]["reference"] = "midcourse-lab/other:release-baseline"
        write_file(manifest_path, json.dumps(data))

        with self.assertRaisesRegex(workspace_bundle.BundleError, "未声明 images.zenoh_router"):
            self.create_baseline()
        self.assertFalse(self.output.exists())

    def test_tampered_archive_is_rejected_without_docker(self) -> None:
        self.create_baseline(with_cache=False)
        archive = self.output / "midcourse_lab/images/simulator.tar"
        archive.write_text("tampered\n", encoding="utf-8")

        with mock.patch.object(baseline_init.shutil, "which", side_effect=AssertionError("不应查找 Docker")):
            result = baseline_init.main(["--baseline-root", str(self.output), "--verify-only"])
        self.assertEqual(result, 2)

    def test_imports_cache_and_six_runtime_images_before_initializing(self) -> None:
        self.create_baseline()
        calls: list[list[str]] = []

        def fake_run(command: list[str]) -> None:
            calls.append(command)

        with mock.patch.object(baseline_init.shutil, "which", return_value="/usr/bin/docker"), \
             mock.patch.object(baseline_init, "configure_development_repositories"), \
             mock.patch.object(baseline_init, "run", side_effect=fake_run):
            result = baseline_init.main(["--baseline-root", str(self.output), "--no-init"])

        self.assertEqual(result, 0)
        self.assertEqual(len(calls), 14)
        self.assertEqual(calls[0][:3], ["/usr/bin/docker", "load", "--input"])
        self.assertEqual(calls[1], ["/usr/bin/docker", "image", "inspect", self.cache_reference])
        loaded = [call[-1] for call in calls if call[1:2] == ["load"]]
        self.assertEqual(len(loaded), 7)
        self.assertEqual(calls[-1], ["/usr/bin/docker", "image", "inspect", self.references["console_web"]])

    def test_offline_nvidia_toolkit_is_copied_and_must_be_configured_before_import(self) -> None:
        toolkit = self.root / "nvidia-toolkit"
        packages = []
        for name in offline_toolkit.PACKAGE_NAMES:
            archive = toolkit / f"{name}_1.20.1-1_amd64.deb"
            archive.parent.mkdir(parents=True, exist_ok=True)
            archive.write_bytes(name.encode("utf-8"))
            packages.append(
                offline_toolkit.OfflinePackage(
                    name=name,
                    version="1.20.1-1",
                    archive=archive,
                    sha256=digest(archive),
                )
            )
        (toolkit / "manifest.ini").write_text(
            offline_toolkit.render_manifest(tuple(packages)), encoding="utf-8"
        )
        workspace_bundle.create_bundle(
            self.project,
            self.px4,
            self.assets,
            self.output,
            runtime_images_dir=self.images,
            offline_nvidia_toolkit_dir=toolkit,
        )
        description = baseline.validate_baseline(self.output)
        self.assertIsNotNone(description.offline_nvidia_toolkit)

        with mock.patch.object(baseline_init.shutil, "which", return_value="/usr/bin/docker"), \
             mock.patch.object(baseline_init, "configure_development_repositories"), \
             mock.patch.object(baseline_init.subprocess, "run", return_value=mock.Mock(returncode=0, stdout='{"runc": {}}')):
            result = baseline_init.main(["--baseline-root", str(self.output), "--no-init"])
        self.assertEqual(result, 2)


if __name__ == "__main__":
    unittest.main()
