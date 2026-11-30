#!/usr/bin/env python3
"""离线 NVIDIA Container Toolkit 包准备的元数据解析回归。"""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
MODULE_PATH = SCRIPTS / "prepare_offline_nvidia_toolkit.py"
SPEC = importlib.util.spec_from_file_location("prepare_offline_nvidia_toolkit", MODULE_PATH)
assert SPEC is not None and SPEC.loader is not None
prepare = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = prepare
SPEC.loader.exec_module(prepare)
INSTALLER_PATH = SCRIPTS / "install_offline_nvidia_toolkit.py"
INSTALLER_SPEC = importlib.util.spec_from_file_location("install_offline_nvidia_toolkit", INSTALLER_PATH)
assert INSTALLER_SPEC is not None and INSTALLER_SPEC.loader is not None
installer = importlib.util.module_from_spec(INSTALLER_SPEC)
sys.modules[INSTALLER_SPEC.name] = installer
INSTALLER_SPEC.loader.exec_module(installer)


class OfflineNvidiaToolkitTest(unittest.TestCase):
    def test_archive_metadata_parses_dpkg_deb_field_labels(self) -> None:
        result = mock.Mock(
            returncode=0,
            stdout="Package: libnvidia-container1\nVersion: 1.20.1-1\nArchitecture: amd64\n",
        )
        with mock.patch.object(prepare.subprocess, "run", return_value=result):
            metadata = prepare.archive_metadata(Path("/tmp/libnvidia-container1.deb"))
        self.assertEqual(metadata, ("libnvidia-container1", "1.20.1-1", "amd64"))

    def test_archive_metadata_rejects_missing_required_field(self) -> None:
        result = mock.Mock(returncode=0, stdout="Package: package\nVersion: 1.20.1-1\n")
        with mock.patch.object(prepare.subprocess, "run", return_value=result):
            with self.assertRaisesRegex(prepare.PrepareError, "元数据不完整"):
                prepare.archive_metadata(Path("/tmp/incomplete.deb"))

    def test_installer_finds_wsl_nvidia_smi_outside_sudo_path(self) -> None:
        with mock.patch.object(installer.shutil, "which", return_value=None), \
             mock.patch.object(installer.Path, "is_file", return_value=True), \
             mock.patch.object(installer.Path, "stat", return_value=SimpleNamespace(st_mode=0o755)):
            self.assertEqual(installer.nvidia_smi(), "/usr/lib/wsl/lib/nvidia-smi")


if __name__ == "__main__":
    unittest.main()
