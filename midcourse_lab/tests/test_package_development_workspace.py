#!/usr/bin/env python3
"""可迁移开发工作区打包脚本的回归测试。"""

from __future__ import annotations

import configparser
import hashlib
import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "scripts" / "package_development_workspace.py"
SPEC = importlib.util.spec_from_file_location("package_development_workspace", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
workspace_bundle = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = workspace_bundle
SPEC.loader.exec_module(workspace_bundle)


def write_file(path: Path, contents: str = "") -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(contents, encoding="utf-8")


def git(directory: Path, *arguments: str) -> None:
    subprocess.run(["git", "-C", str(directory), *arguments], check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)


class DevelopmentWorkspaceBundleTest(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary_directory = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary_directory.name)
        self.px4 = self.root / "PX4-Autopilot"
        self.assets = self.root / "px4-gazebo-assets"
        self.project = self.px4 / "midcourse_lab"
        self.output = self.root / "bundle"

        write_file(self.px4 / "scenarios/02_rocket_two_axis_pod/start.sh", "#!/usr/bin/env bash\n")
        write_file(self.px4 / "src/main.cpp", "int main() {}\n")
        write_file(self.project / "sources/source-lock.ini", "[onboard]\ncommit = test\n")
        write_file(self.project / "sources/algorithm/midcourse_alg/src/algorithm.cpp", "int guidance() { return 1; }\n")
        write_file(self.project / "sources/algorithm/midcourse_alg/build/object.o", "generated algorithm build\n")
        write_file(self.project / "sources/onboard/CMakeLists.txt", "project(onboard)\n")
        write_file(self.project / "sources/common/common_include/example.h", "#pragma once\n")
        write_file(self.project / "scripts/tool.py", "print('tool')\n")
        write_file(self.project / "runtime/.gitkeep")
        write_file(self.project / "runtime/build-release.log", "generated log\n")
        write_file(self.project / "images/.gitkeep")
        write_file(self.project / "images/simulator-release.tar", "generated image\n")
        write_file(self.project / "images/manifest.json", "{}\n")
        write_file(self.project / ".release-context/old/context.txt", "generated context\n")
        write_file(self.project / "dist/old/package.txt", "generated release\n")
        write_file(self.project / "build/cache/object.o", "generated build\n")
        write_file(self.project / "config/lab.toml", "machine local configuration\n")
        write_file(self.project / "config/lab.example.toml", "template configuration\n")
        write_file(self.assets / "worlds/test.sdf", "<sdf/>\n")
        write_file(self.assets / "build/cache.bin", "generated build\n")
        write_file(self.assets / ".venv-linux/bin/python", "generated environment\n")
        write_file(self.assets / ".venv-zhongke-d80/bin/python", "generated named environment\n")

        git(self.px4, "init", "--quiet")
        git(self.px4, "config", "user.email", "test@example.invalid")
        git(self.px4, "config", "user.name", "Test User")
        git(self.px4, "add", ".")
        git(self.px4, "commit", "--quiet", "-m", "base")
        for repository in (
            self.project / "sources/algorithm/midcourse_alg",
            self.project / "sources/onboard",
            self.project / "sources/common",
        ):
            git(repository, "init", "--quiet")
            git(repository, "config", "user.email", "test@example.invalid")
            git(repository, "config", "user.name", "Test User")
            git(repository, "add", ".")
            git(repository, "commit", "--quiet", "-m", "源码基线")
        write_file(self.px4 / "src/changed.cpp", "dirty\n")
        git(self.assets, "init", "--quiet")
        git(self.assets, "config", "user.email", "test@example.invalid")
        git(self.assets, "config", "user.name", "Test User")
        git(self.assets, "add", ".")
        git(self.assets, "commit", "--quiet", "-m", "base")

    def tearDown(self) -> None:
        self.temporary_directory.cleanup()

    def test_creates_portable_workspace_and_lock_without_generated_outputs(self) -> None:
        result = workspace_bundle.create_bundle(self.project, self.px4, self.assets, self.output)

        self.assertEqual(result, self.output)
        self.assertTrue((self.output / "midcourse_lab/sources/source-lock.ini").is_file())
        self.assertTrue((self.output / "midcourse_lab/runtime/.gitkeep").is_file())
        self.assertTrue((self.output / "midcourse_lab/images/.gitkeep").is_file())
        self.assertTrue((self.output / "PX4-Autopilot/src/main.cpp").is_file())
        self.assertTrue((self.output / "px4-gazebo-assets/worlds/test.sdf").is_file())
        self.assertTrue((self.output / "midcourse_lab/sources/algorithm/midcourse_alg/.git/HEAD").is_file())
        self.assertTrue((self.output / "midcourse_lab/sources/onboard/.git/HEAD").is_file())
        self.assertTrue((self.output / "midcourse_lab/sources/common/.git/HEAD").is_file())

        for excluded in (
            "midcourse_lab/.release-context",
            "midcourse_lab/dist",
            "midcourse_lab/runtime/build-release.log",
            "midcourse_lab/images/simulator-release.tar",
            "midcourse_lab/images/manifest.json",
            "midcourse_lab/build",
            "midcourse_lab/config/lab.toml",
            "PX4-Autopilot/midcourse_lab",
            "PX4-Autopilot/.git",
            "px4-gazebo-assets/build",
            "px4-gazebo-assets/.git",
            "px4-gazebo-assets/.venv-linux",
            "px4-gazebo-assets/.venv-zhongke-d80",
        ):
            self.assertFalse((self.output / excluded).exists(), excluded)

        parser = configparser.ConfigParser(interpolation=None)
        parser.read(self.output / "development-lock.ini", encoding="utf-8")
        self.assertEqual(parser.get("format", "name"), "midcourse_lab_development_lock")
        self.assertEqual(parser.getint("format", "version"), 1)
        self.assertEqual(
            parser.get("px4", "git_head"),
            subprocess.check_output(["git", "-C", str(self.px4), "rev-parse", "HEAD"], text=True).strip(),
        )
        self.assertEqual(parser.get("px4", "git_dirty"), "true")
        self.assertEqual(parser.get("px4", "changed_paths_json"), '["src/changed.cpp"]')
        self.assertEqual(
            parser.get("assets", "git_head"),
            subprocess.check_output(["git", "-C", str(self.assets), "rev-parse", "HEAD"], text=True).strip(),
        )
        self.assertEqual(parser.get("assets", "git_dirty"), "false")
        expected_checksum = hashlib.sha256((self.project / "sources/source-lock.ini").read_bytes()).hexdigest()
        self.assertEqual(parser.get("project", "sources_lock_sha256"), expected_checksum)
        self.assertEqual(
            parser.get("project", "algorithm_tree_sha256"),
            workspace_bundle.tree_sha256(self.project / "sources/algorithm/midcourse_alg"),
        )

        self.assertTrue((self.project / "runtime/build-release.log").is_file())
        self.assertTrue((self.project / "images/simulator-release.tar").is_file())

    def test_algorithm_tree_hash_changes_for_source_but_not_ignored_build_output(self) -> None:
        algorithm_root = self.project / "sources/algorithm/midcourse_alg"
        original = workspace_bundle.tree_sha256(algorithm_root)

        write_file(algorithm_root / "build/new-object.o", "another generated object\n")
        self.assertEqual(workspace_bundle.tree_sha256(algorithm_root), original)

        write_file(algorithm_root / "src/algorithm.cpp", "int guidance() { return 2; }\n")
        self.assertNotEqual(workspace_bundle.tree_sha256(algorithm_root), original)

    def test_dry_run_does_not_create_output(self) -> None:
        result = workspace_bundle.create_bundle(self.project, self.px4, self.assets, self.output, dry_run=True)

        self.assertEqual(result, self.output)
        self.assertFalse(self.output.exists())

    def test_rejects_output_inside_input_tree(self) -> None:
        with self.assertRaisesRegex(workspace_bundle.BundleError, "输入工作树内"):
            workspace_bundle.create_bundle(self.project, self.px4, self.assets, self.project / "portable")


if __name__ == "__main__":
    unittest.main()
