#!/usr/bin/env python3
"""纯运行发布包不能携带开发基线缓存的回归测试。"""

from __future__ import annotations

import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
MODULE_PATH = ROOT / "scripts" / "package_release.py"
SPEC = importlib.util.spec_from_file_location("package_release", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
package_release = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = package_release
SPEC.loader.exec_module(package_release)


class PackageReleaseTest(unittest.TestCase):
    def test_release_inventory_contains_algorithm_overlay_installer(self) -> None:
        self.assertIn("scripts/algorithm_artifact.py", package_release.RELEASE_FILES)
        self.assertIn("scripts/install_algorithm_artifact.py", package_release.RELEASE_FILES)
        self.assertIn("scripts/runtime_regression.py", package_release.RELEASE_FILES)
        self.assertIn("docs/TARGET_DEPLOYMENT.md", package_release.RELEASE_FILES)

    def test_copies_only_runtime_manifest_entries_not_plane_builder_cache(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            images = root / "images"
            images.mkdir()
            runtime = images / "plane.tar"
            runtime.write_bytes(b"runtime")
            cache = images / "plane-builder-cache.tar"
            cache.write_bytes(b"cache")
            manifest = {
                "version": "test",
                "images": [
                    {
                        "archive": "images/plane.tar",
                        "sha256": hashlib.sha256(runtime.read_bytes()).hexdigest(),
                        "reference": "midcourse-lab/plane:release-test",
                    }
                ],
            }
            (images / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
            output = root / "release"
            output.mkdir()

            with mock.patch.object(package_release, "ROOT", root):
                checked = package_release.validate_manifest()
                package_release.copy_runtime_images(checked, output)

            self.assertTrue((output / "images/manifest.json").is_file())
            self.assertEqual((output / "images/plane.tar").read_bytes(), b"runtime")
            self.assertFalse((output / "images/plane-builder-cache.tar").exists())


if __name__ == "__main__":
    unittest.main()
