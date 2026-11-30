#!/usr/bin/env python3
"""算法热替换产物与目标机安装器的无 Docker 回归。"""

from __future__ import annotations

import configparser
import importlib.util
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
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


artifact_format = load_module("algorithm_artifact_for_test", "algorithm_artifact.py")
artifact_builder = load_module("build_algorithm_artifact_for_test", "build_algorithm_artifact.py")
artifact_installer = load_module("install_algorithm_artifact_for_test", "install_algorithm_artifact.py")


def write_minimal_algorithm_library(path: Path) -> None:
    """写出含 SONAME 的最小 x86_64 ELF64，共享对象校验无需编译器。"""
    raw = bytearray(512)
    raw[:16] = b"\x7fELF\x02\x01\x01" + b"\0" * 9
    struct.pack_into("<HHI", raw, 16, 3, 62, 1)  # ET_DYN, EM_X86_64, EV_CURRENT
    struct.pack_into("<Q", raw, 32, 64)  # e_phoff
    struct.pack_into("<HH", raw, 54, 56, 2)  # e_phentsize, e_phnum
    struct.pack_into("<IIQQQQQQ", raw, 64, 1, 5, 0, 0, 0, len(raw), len(raw), 4096)  # PT_LOAD
    struct.pack_into("<IIQQQQQQ", raw, 120, 2, 0, 256, 256, 0, 64, 64, 8)  # PT_DYNAMIC
    struct.pack_into("<qQ", raw, 256, 5, 400)  # DT_STRTAB
    struct.pack_into("<qQ", raw, 272, 10, len(b"libmidcourse_alg.so\0"))  # DT_STRSZ
    struct.pack_into("<qQ", raw, 288, 14, 0)  # DT_SONAME
    struct.pack_into("<qQ", raw, 304, 0, 0)  # DT_NULL
    raw[400:421] = b"libmidcourse_alg.so\0"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(raw)


def write_contract_headers(root: Path) -> Path:
    common = root / "common_include"
    (common / "algorithm").mkdir(parents=True)
    (common / "algorithm" / "midcourse_alg.h").write_text("#pragma once\n", encoding="utf-8")
    (common / "geo_types.h").write_text("#pragma once\n", encoding="utf-8")
    return common


class AlgorithmArtifactTest(unittest.TestCase):
    def test_read_artifact_checks_hash_elf_soname_and_contract(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            common = write_contract_headers(root)
            package = root / "artifact"
            library = package / artifact_format.LIBRARY_NAME
            write_minimal_algorithm_library(library)
            manifest = artifact_format.render_artifact_manifest(
                library_sha256=artifact_format.sha256_file(library),
                soname=artifact_format.LIBRARY_NAME,
                hashes=artifact_format.contract_hashes(common),
                builder_image="midcourse-lab/algorithm-builder:ubuntu22.04",
            )
            (package / artifact_format.ARTIFACT_MANIFEST_NAME).write_text(manifest, encoding="utf-8")

            description = artifact_format.read_artifact(package)

            self.assertEqual(description.library, library)
            self.assertEqual(description.soname, artifact_format.LIBRARY_NAME)

    def test_read_artifact_rejects_forged_soname(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            common = write_contract_headers(root)
            package = root / "artifact"
            library = package / artifact_format.LIBRARY_NAME
            write_minimal_algorithm_library(library)
            manifest = artifact_format.render_artifact_manifest(
                library_sha256=artifact_format.sha256_file(library),
                soname=artifact_format.LIBRARY_NAME,
                hashes=artifact_format.contract_hashes(common),
                builder_image="midcourse-lab/algorithm-builder:ubuntu22.04",
            ).replace("soname = libmidcourse_alg.so", "soname = libforged.so")
            (package / artifact_format.ARTIFACT_MANIFEST_NAME).write_text(manifest, encoding="utf-8")

            with self.assertRaisesRegex(artifact_format.AlgorithmArtifactError, "artifact.soname"):
                artifact_format.read_artifact(package)

    def test_builder_uses_imported_ubuntu22_image_and_produces_package(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            algorithm = root / "algorithm"
            algorithm.mkdir()
            (algorithm / "CMakeLists.txt").write_text("cmake_minimum_required(VERSION 3.16)\n", encoding="utf-8")
            common = write_contract_headers(root)
            output = root / "output"
            calls: list[list[str]] = []

            def fake_run(command: list[str], **_: object) -> subprocess.CompletedProcess[str]:
                calls.append(command)
                if command[1:3] == ["image", "inspect"]:
                    return subprocess.CompletedProcess(command, 0)
                for index, item in enumerate(command):
                    if item == "--mount" and "dst=/out" in command[index + 1]:
                        source = next(part.removeprefix("src=") for part in command[index + 1].split(",") if part.startswith("src="))
                        write_minimal_algorithm_library(Path(source) / artifact_format.LIBRARY_NAME)
                        break
                return subprocess.CompletedProcess(command, 0)

            with mock.patch.object(artifact_builder.shutil, "which", return_value="docker"), \
                    mock.patch.object(artifact_builder.subprocess, "run", side_effect=fake_run):
                artifact_builder.build_artifact(algorithm, common, output)

            self.assertTrue((output / artifact_format.LIBRARY_NAME).is_file())
            self.assertTrue((output / artifact_format.ARTIFACT_MANIFEST_NAME).is_file())
            run_command = calls[1]
            self.assertIn("--network=none", run_command)
            self.assertIn("midcourse-lab/algorithm-builder:ubuntu22.04", run_command)

    def test_install_rejects_active_mission_without_force(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            runtime = root / "runtime"
            runtime.mkdir()
            (runtime / "mission.json").write_text('{"state":"running"}\n', encoding="utf-8")
            with mock.patch.object(artifact_installer, "ROOT", root):
                with self.assertRaisesRegex(artifact_installer.InstallError, "拒绝重启"):
                    artifact_installer.ensure_mission_inactive(force=False)

    def test_install_copies_validated_artifact_without_rebuilding_plane(self) -> None:
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            common = write_contract_headers(root)
            package = root / "artifact"
            library = package / artifact_format.LIBRARY_NAME
            write_minimal_algorithm_library(library)
            hashes = artifact_format.contract_hashes(common)
            (package / artifact_format.ARTIFACT_MANIFEST_NAME).write_text(
                artifact_format.render_artifact_manifest(
                    library_sha256=artifact_format.sha256_file(library),
                    soname=artifact_format.LIBRARY_NAME,
                    hashes=hashes,
                    builder_image="midcourse-lab/algorithm-builder:ubuntu22.04",
                ),
                encoding="utf-8",
            )
            overlay = root / "runtime" / "algorithm"
            with mock.patch.object(artifact_installer, "ROOT", root), \
                    mock.patch.object(artifact_installer, "OVERLAY_DIR", overlay), \
                    mock.patch.object(artifact_installer, "require_docker", return_value="docker"), \
                    mock.patch.object(artifact_installer, "plane_image_reference", return_value="plane:current"), \
                    mock.patch.object(artifact_installer, "image_exists"), \
                    mock.patch.object(artifact_installer, "plane_contract_hashes", return_value=hashes), \
                    mock.patch.object(artifact_installer, "check_dynamic_linking"), \
                    mock.patch.object(artifact_installer, "plane_is_running", return_value=False):
                artifact_installer.apply_artifact(package)

            self.assertEqual((overlay / artifact_format.LIBRARY_NAME).read_bytes(), library.read_bytes())
            parser = configparser.ConfigParser(interpolation=None)
            parser.read(overlay / artifact_format.ARTIFACT_MANIFEST_NAME, encoding="utf-8")
            self.assertEqual(parser.get("artifact", "library"), artifact_format.LIBRARY_NAME)


if __name__ == "__main__":
    unittest.main()
