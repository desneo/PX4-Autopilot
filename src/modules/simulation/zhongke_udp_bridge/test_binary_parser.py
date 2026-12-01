#!/usr/bin/env python3
"""编译生产解析器与发布函数，验证中科32字节原始遥测映射。"""
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parent
MSG = ROOT.parents[3] / "msg" / "DytZhongkeTelemetry.msg"


def schema():
    return [line.split("#", 1)[0].split() for line in MSG.read_text().splitlines()
            if line.split("#", 1)[0].strip()]


def frame(offset_x=7.5):
    raw = bytearray(32)
    raw[:4] = bytes((0xEE, 0x16, 0x24, 0x81))
    zoom = 513
    raw[4] = zoom & 0xFF
    raw[5] = 0xF0 | (zoom >> 8)
    values = ((6, round(offset_x / .05)), (8, -65), (10, 150), (12, -1250),
              (14, 4525), (20, -75), (22, 225), (24, 350))
    for offset, value in values:
        struct.pack_into("<h", raw, offset, value)
    struct.pack_into("<H", raw, 26, 1235)
    raw[28] = 0x80
    raw[31] = sum(raw[:31]) & 0xFF
    return bytes(raw)


EXPECTED = dict(status1=0x24, status2=0x81, status3=0xF2, zoom=51.3,
                offset_x=7.5, offset_y=-3.25, frame_roll=1.5,
                frame_pitch=-12.5, frame_yaw=45.25, roll_rate=-.75,
                pitch_rate=2.25, yaw_rate=3.5, laser_range=123.5, self_check=0x80)


class ZhongkeBinaryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="px4-zhongke-binary-")
        cls.addClassCleanup(cls.temp.cleanup)
        directory = Path(cls.temp.name)
        header = directory / "uORB/topics/dyt_zhongke_telemetry.h"
        header.parent.mkdir(parents=True)
        types = {"uint8": "uint8_t", "uint64": "uint64_t", "float32": "float"}
        cls.names = [name for _, name in schema()]
        members = [f"{types[kind]} {name} {{}};" for kind, name in schema()]
        outputs = "\n".join(f" << ' ' << +msg.{name}" for name in cls.names)
        header.write_text("#pragma once\n#include <cstdint>\nstruct dyt_zhongke_telemetry_s {\n"
                          + "\n".join(members) + "\n};\n")
        source = (ROOT / "ZhongkeUdpBridge.cpp").read_text()
        start = source.index("\tvoid publish(dyt_zhongke_telemetry_s &message)")
        publish = source[start:source.index("\n\tuint16_t _port", start)]
        harness = r'''
#include "ZhongkeBinaryParser.hpp"
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
#define PX4_ERR(...) fprintf(stderr, __VA_ARGS__)
uint64_t hrt_absolute_time() { return 424242; }
struct CapturePublisher {
    dyt_zhongke_telemetry_s message{};
    bool publish(const dyt_zhongke_telemetry_s &value) { message = value; return true; }
};
class ProductionPublisher {
public:
PUBLISH_SOURCE
    CapturePublisher _publisher{};
    uint32_t _publications{0};
    uint64_t _last_rx{0};
};
int nibble(char value) {
    if (value >= '0' && value <= '9') return value - '0';
    if (value >= 'a' && value <= 'f') return value - 'a' + 10;
    if (value >= 'A' && value <= 'F') return value - 'A' + 10;
    return -1;
}
int main() {
    std::string input;
    while (std::getline(std::cin, input)) {
        std::vector<uint8_t> raw;
        bool hex_ok = input.size() % 2 == 0;
        for (size_t i = 0; hex_ok && i < input.size(); i += 2) {
            int high = nibble(input[i]), low = nibble(input[i + 1]);
            if (high < 0 || low < 0) { hex_ok = false; break; }
            raw.push_back(static_cast<uint8_t>((high << 4) | low));
        }
        dyt_zhongke_telemetry_s parsed{};
        bool ok = hex_ok && zhongke_udp::parse_frame(raw.data(), raw.size(), parsed);
        ProductionPublisher bridge;
        if (ok) bridge.publish(parsed);
        const auto &msg = bridge._publisher.message;
        std::cout << ok << ' ' << bridge._publications << std::setprecision(17)
OUTPUT_SOURCE << '\n';
    }
}
'''.replace("PUBLISH_SOURCE", publish).replace("OUTPUT_SOURCE", outputs)
        cpp = directory / "parser_test.cpp"
        cpp.write_text(harness)
        cls.executable = directory / "parser_test"
        subprocess.run(["g++", "-std=c++14", "-O2", "-Wall", "-Wextra", "-Werror",
                        "-I", str(directory), "-I", str(ROOT), str(cpp), "-o", str(cls.executable)],
                       check=True, capture_output=True, text=True)

    def parse(self, payload):
        output = subprocess.run([str(self.executable)], input=payload.hex() + "\n", check=True,
                                capture_output=True, text=True).stdout.strip().split()
        self.assertEqual(len(output), len(self.names) + 2)
        return bool(int(output[0])), int(output[1]), dict(zip(self.names, map(float, output[2:])))

    def test_complete_frame_maps_every_field_and_px4_timestamp(self):
        ok, publications, message = self.parse(frame())
        self.assertTrue(ok)
        self.assertEqual(publications, 1)
        self.assertEqual(message["timestamp"], 424242)
        for name, expected in EXPECTED.items():
            self.assertAlmostEqual(message[name], expected, places=4, msg=name)

    def test_length_header_checksum_and_json_are_rejected(self):
        valid = frame()
        variants = [b"", valid[:-1], valid + b"\0", bytes((0xED,)) + valid[1:],
                    b'{"status1":36}']
        broken = bytearray(valid)
        broken[14] ^= 1
        variants.append(bytes(broken))
        for payload in variants:
            with self.subTest(size=len(payload), prefix=payload[:4]):
                ok, publications, _ = self.parse(payload)
                self.assertFalse(ok)
                self.assertEqual(publications, 0)


if __name__ == "__main__":
    unittest.main()
