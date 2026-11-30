#!/usr/bin/env python3
"""中制导算法热替换产物的格式、校验与 ABI 工具。"""

from __future__ import annotations

import configparser
from dataclasses import dataclass
import hashlib
from pathlib import Path
import struct


LIBRARY_NAME = "libmidcourse_alg.so"
ARTIFACT_MANIFEST_NAME = "algorithm-artifact.ini"
PLANE_ABI_MANIFEST_NAME = "algorithm-abi.ini"
FORMAT_VERSION = "1"
CONTRACT_HEADERS = (
    ("midcourse_alg_h_sha256", Path("algorithm/midcourse_alg.h")),
    ("geo_types_h_sha256", Path("geo_types.h")),
)
ELF_MACHINE_X86_64 = 62
ELF_TYPE_SHARED_OBJECT = 3


class AlgorithmArtifactError(RuntimeError):
    """算法产物不符合可部署契约时抛出。"""


@dataclass(frozen=True)
class AlgorithmArtifact:
    root: Path
    library: Path
    sha256: str
    soname: str
    contract_hashes: dict[str, str]


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def contract_hashes(common_include: Path) -> dict[str, str]:
    """计算所有公共 ABI 头的确定性哈希。"""
    result: dict[str, str] = {}
    for key, relative_path in CONTRACT_HEADERS:
        header = common_include / relative_path
        if not header.is_file():
            raise AlgorithmArtifactError(f"缺少算法 ABI 契约头: {header}")
        result[key] = sha256_file(header)
    return result


def _parser_from_file(path: Path) -> configparser.ConfigParser:
    if not path.is_file():
        raise AlgorithmArtifactError(f"算法清单不存在: {path}")
    parser = configparser.ConfigParser(interpolation=None)
    try:
        parser.read_string(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, configparser.Error) as error:
        raise AlgorithmArtifactError(f"算法清单格式错误: {path}: {error}") from error
    return parser


def _require(parser: configparser.ConfigParser, section: str, key: str, label: str) -> str:
    if not parser.has_section(section):
        raise AlgorithmArtifactError(f"算法清单缺少 [{section}] section")
    value = parser.get(section, key, fallback="").strip()
    if not value:
        raise AlgorithmArtifactError(f"算法清单缺少 {label}")
    return value


def _require_sha256(parser: configparser.ConfigParser, section: str, key: str, label: str) -> str:
    value = _require(parser, section, key, label)
    if len(value) != 64 or any(character not in "0123456789abcdef" for character in value):
        raise AlgorithmArtifactError(f"算法清单 {label} 必须为小写 SHA-256")
    return value


def _parse_elf64_shared_object(path: Path) -> str:
    """读取 x86_64 ELF 的 SONAME，避免信任可被手工伪造的 INI 字段。"""
    try:
        raw = path.read_bytes()
    except OSError as error:
        raise AlgorithmArtifactError(f"无法读取算法库: {path}: {error}") from error
    if len(raw) < 64 or raw[:4] != b"\x7fELF" or raw[4:7] != b"\x02\x01\x01":
        raise AlgorithmArtifactError("算法库必须是小端 ELF64 文件")
    elf_type, machine = struct.unpack_from("<HH", raw, 16)
    if elf_type != ELF_TYPE_SHARED_OBJECT or machine != ELF_MACHINE_X86_64:
        raise AlgorithmArtifactError("算法库必须是 x86_64 ELF 共享对象")
    program_offset = struct.unpack_from("<Q", raw, 32)[0]
    program_entry_size, program_count = struct.unpack_from("<HH", raw, 54)
    if program_entry_size < 56 or program_count == 0:
        raise AlgorithmArtifactError("算法库 ELF program header 非法")
    program_headers: list[tuple[int, int, int, int, int]] = []
    dynamic_offset = dynamic_size = None
    for index in range(program_count):
        offset = program_offset + index * program_entry_size
        if offset + 56 > len(raw):
            raise AlgorithmArtifactError("算法库 ELF program header 越界")
        segment_type, _, file_offset, virtual_address, _, file_size, _, _ = struct.unpack_from(
            "<IIQQQQQQ", raw, offset
        )
        program_headers.append((segment_type, file_offset, virtual_address, file_size, 0))
        if segment_type == 2:  # PT_DYNAMIC
            dynamic_offset, dynamic_size = file_offset, file_size
    if dynamic_offset is None or dynamic_size is None or dynamic_offset + dynamic_size > len(raw):
        raise AlgorithmArtifactError("算法库缺少有效的 ELF dynamic section")
    string_table_address = string_table_size = soname_offset = None
    for offset in range(dynamic_offset, dynamic_offset + dynamic_size, 16):
        if offset + 16 > len(raw):
            raise AlgorithmArtifactError("算法库 ELF dynamic section 越界")
        tag, value = struct.unpack_from("<qQ", raw, offset)
        if tag == 0:  # DT_NULL
            break
        if tag == 5:  # DT_STRTAB
            string_table_address = value
        elif tag == 10:  # DT_STRSZ
            string_table_size = value
        elif tag == 14:  # DT_SONAME
            soname_offset = value
    if string_table_address is None or string_table_size is None or soname_offset is None:
        raise AlgorithmArtifactError("算法库缺少 SONAME")
    string_table_file_offset = None
    for segment_type, file_offset, virtual_address, file_size, _ in program_headers:
        if segment_type == 1 and virtual_address <= string_table_address < virtual_address + file_size:
            string_table_file_offset = file_offset + string_table_address - virtual_address
            break
    if string_table_file_offset is None:
        raise AlgorithmArtifactError("算法库 SONAME 字符串表无法定位")
    string_start = string_table_file_offset + soname_offset
    string_end = string_table_file_offset + string_table_size
    if string_start >= string_end or string_end > len(raw):
        raise AlgorithmArtifactError("算法库 SONAME 偏移非法")
    terminator = raw.find(b"\0", string_start, string_end)
    if terminator == -1:
        raise AlgorithmArtifactError("算法库 SONAME 未终止")
    try:
        return raw[string_start:terminator].decode("ascii")
    except UnicodeDecodeError as error:
        raise AlgorithmArtifactError("算法库 SONAME 不是 ASCII") from error


def validate_library(path: Path) -> str:
    """验证库的架构与 SONAME，返回实际 SONAME。"""
    if not path.is_file():
        raise AlgorithmArtifactError(f"算法库不存在: {path}")
    soname = _parse_elf64_shared_object(path)
    if soname != LIBRARY_NAME:
        raise AlgorithmArtifactError(f"算法库 SONAME 必须为 {LIBRARY_NAME}，实际为 {soname}")
    return soname


def render_artifact_manifest(*, library_sha256: str, soname: str, hashes: dict[str, str], builder_image: str) -> str:
    """生成与目标机校验器共享的算法产物清单。"""
    lines = [
        "; 外部算法构建产物；目标机仅接受通过 ABI 与 ELF 校验的目录。",
        "[artifact]",
        f"format = {FORMAT_VERSION}",
        f"library = {LIBRARY_NAME}",
        f"sha256 = {library_sha256}",
        "architecture = x86_64",
        f"soname = {soname}",
        "",
        "[contract]",
    ]
    lines.extend(f"{key} = {hashes[key]}" for key, _ in CONTRACT_HEADERS)
    lines.extend(["", "[build]", "platform = ubuntu22.04", f"builder_image = {builder_image}", ""])
    return "\n".join(lines)


def read_artifact(root: Path) -> AlgorithmArtifact:
    """校验外部算法产物包，并返回可部署库的描述。"""
    root = root.expanduser().resolve()
    parser = _parser_from_file(root / ARTIFACT_MANIFEST_NAME)
    if _require(parser, "artifact", "format", "artifact.format") != FORMAT_VERSION:
        raise AlgorithmArtifactError(f"不支持的算法产物格式: {parser.get('artifact', 'format', fallback='')}")
    library_name = _require(parser, "artifact", "library", "artifact.library")
    if library_name != LIBRARY_NAME:
        raise AlgorithmArtifactError(f"算法清单 artifact.library 必须为 {LIBRARY_NAME}")
    if _require(parser, "artifact", "architecture", "artifact.architecture") != "x86_64":
        raise AlgorithmArtifactError("算法清单 artifact.architecture 必须为 x86_64")
    expected_soname = _require(parser, "artifact", "soname", "artifact.soname")
    if expected_soname != LIBRARY_NAME:
        raise AlgorithmArtifactError(f"算法清单 artifact.soname 必须为 {LIBRARY_NAME}")
    expected_sha256 = _require_sha256(parser, "artifact", "sha256", "artifact.sha256")
    library = root / LIBRARY_NAME
    actual_sha256 = sha256_file(library) if library.is_file() else ""
    if actual_sha256 != expected_sha256:
        raise AlgorithmArtifactError("算法库 SHA-256 与算法清单不一致")
    actual_soname = validate_library(library)
    if actual_soname != expected_soname:
        raise AlgorithmArtifactError("算法库 SONAME 与算法清单不一致")
    hashes = {
        key: _require_sha256(parser, "contract", key, f"contract.{key}")
        for key, _ in CONTRACT_HEADERS
    }
    return AlgorithmArtifact(root, library, expected_sha256, actual_soname, hashes)


def render_plane_abi_manifest(hashes: dict[str, str]) -> str:
    """渲染随 plane 镜像交付的 ABI 契约说明。"""
    lines = [
        "; 此文件由 services/flight/Dockerfile 在构建 plane 时生成。",
        "[algorithm]",
        f"format = {FORMAT_VERSION}",
        f"library = {LIBRARY_NAME}",
        "architecture = x86_64",
        f"soname = {LIBRARY_NAME}",
        "",
        "[contract]",
    ]
    lines.extend(f"{key} = {hashes[key]}" for key, _ in CONTRACT_HEADERS)
    lines.append("")
    return "\n".join(lines)


def read_plane_abi_manifest_text(raw_text: str) -> dict[str, str]:
    """解析从当前 plane 镜像读出的 ABI 清单。"""
    parser = configparser.ConfigParser(interpolation=None)
    try:
        parser.read_string(raw_text)
    except configparser.Error as error:
        raise AlgorithmArtifactError(f"plane ABI 清单格式错误: {error}") from error
    if _require(parser, "algorithm", "format", "algorithm.format") != FORMAT_VERSION:
        raise AlgorithmArtifactError("plane ABI 清单格式不受支持")
    if _require(parser, "algorithm", "library", "algorithm.library") != LIBRARY_NAME:
        raise AlgorithmArtifactError("plane ABI 清单库名不匹配")
    if _require(parser, "algorithm", "architecture", "algorithm.architecture") != "x86_64":
        raise AlgorithmArtifactError("plane ABI 清单架构不匹配")
    if _require(parser, "algorithm", "soname", "algorithm.soname") != LIBRARY_NAME:
        raise AlgorithmArtifactError("plane ABI 清单 SONAME 不匹配")
    return {
        key: _require_sha256(parser, "contract", key, f"contract.{key}")
        for key, _ in CONTRACT_HEADERS
    }

