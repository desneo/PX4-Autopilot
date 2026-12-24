#!/usr/bin/env python3
"""HF-2603 32 字节二进制解析器（Hf2603BinaryParser.hpp）单元测试。"""
from __future__ import annotations

from pathlib import Path
import struct
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parent
MSG = ROOT.parents[3] / "msg" / "DytHf2603Telemetry.msg"


def build_frame(
    *,
    status: int = 0x07,
    pitch_deg: float = -4.25,
    yaw_deg: float = 8.5,
    pitch_los: float = 12.34,
    yaw_los: float = -21.5,
    pitch_mis: float = 2.1,
    yaw_mis: float = -3.45,
    version_raw: int = 100,
    product_id: int = 2,
    fault_code: int = 0,
    gate_w: int = 240,
    gate_h: int = 180,
    img_ts: int = 1234,
    snd_ts: int = 1238,
    frame_count: int = 42,
) -> bytes:
    payload = struct.pack(
        "<BhhhhhhBBBHHHH",
        status,
        int(round(pitch_deg * 100)),
        int(round(yaw_deg * 100)),
        int(round(pitch_los * 100)),
        int(round(yaw_los * 100)),
        int(round(pitch_mis * 100)),
        int(round(yaw_mis * 100)),
        version_raw,
        product_id,
        fault_code,
        gate_w,
        gate_h,
        img_ts,
        snd_ts,
    )
    body = b"\x55\xaa\x55\x20\x90" + payload + struct.pack("<H", frame_count)
    return body + bytes([sum(body[3:31]) & 0xFF])


class Hf2603BinaryParserTest(unittest.TestCase):
    def test_parse_valid_and_reject_corrupt_frames(self) -> None:
        self.assertTrue(MSG.is_file())
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            header = d / "uORB/topics/dyt_hf2603_telemetry.h"
            header.parent.mkdir(parents=True)
            fields = []
            type_map = {"uint64": "uint64_t", "uint16": "uint16_t", "uint8": "uint8_t", "float32": "float"}
            for raw_line in MSG.read_text(encoding="utf-8").splitlines():
                line = raw_line.split("#", 1)[0].strip()
                if not line:
                    continue
                t, name = line.split()
                fields.append(f"  {type_map[t]} {name}{{}};")
            header.write_text(
                "#pragma once\n#include <cstdint>\nstruct dyt_hf2603_telemetry_s {\n"
                + "\n".join(fields) + "\n};\n",
                encoding="utf-8",
            )
            good = build_frame()
            bad_cs = bytearray(good)
            bad_cs[-1] ^= 0xFF
            bad_id = bytearray(good)
            bad_id[4] = 0x80
            bad_id[-1] = sum(bad_id[3:31]) & 0xFF

            cpp = d / "test_main.cpp"
            cpp.write_text(
                f"""
#include <cassert>
#include <cmath>
#include <cstdint>
#include "Hf2603BinaryParser.hpp"

int main() {{
  const uint8_t good[32] = {{{", ".join(str(b) for b in good)}}};
  const uint8_t bad_cs[32] = {{{", ".join(str(b) for b in bad_cs)}}};
  const uint8_t bad_id[32] = {{{", ".join(str(b) for b in bad_id)}}};
  dyt_hf2603_telemetry_s m{{}};
  assert(hf2603_udp::parse_frame(good, 32, m));
  assert(m.status == 0x07);
  assert(std::fabs(m.pitch_angle - (-4.25f)) < 1e-4f);
  assert(std::fabs(m.yaw_angle - 8.5f) < 1e-4f);
  assert(std::fabs(m.pitch_los_rate - 12.34f) < 1e-4f);
  assert(std::fabs(m.yaw_los_rate - (-21.5f)) < 1e-4f);
  assert(std::fabs(m.pitch_misalignment - 2.1f) < 1e-4f);
  assert(std::fabs(m.yaw_misalignment - (-3.45f)) < 1e-4f);
  assert(m.version_raw == 100 && m.product_id == 2 && m.fault_code == 0);
  assert(m.tracking_gate_w == 240 && m.tracking_gate_h == 180);
  assert(m.image_timestamp_ms == 1234 && m.send_timestamp_ms == 1238 && m.frame_count == 42);
  assert(!hf2603_udp::parse_frame(bad_cs, 32, m));
  assert(!hf2603_udp::parse_frame(bad_id, 32, m));
  assert(!hf2603_udp::parse_frame(good, 31, m));
  return 0;
}}
""",
                encoding="utf-8",
            )
            exe = d / "test_bin"
            subprocess.run(
                ["g++", "-std=c++17", f"-I{d}", f"-I{ROOT}", str(cpp), "-o", str(exe)],
                check=True,
            )
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
