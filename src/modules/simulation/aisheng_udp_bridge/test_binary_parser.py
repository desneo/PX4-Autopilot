#!/usr/bin/env python3
"""编译生产解析器与发布函数，验证艾晟/捷联104字节原始遥测映射。"""
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parent
MSG = ROOT.parents[3] / "msg" / "DytAishengTelemetry.msg"


def schema():
    return [line.split("#", 1)[0].split() for line in MSG.read_text().splitlines()
            if line.split("#", 1)[0].strip()]


def frame():
    raw = bytearray(104)
    raw[:5] = bytes((0x55, 0xAA, 0x68, 2, 0xA5))
    for offset, value in ((5, -12345), (7, 2345), (9, -321), (11, 654),
                          (13, -123), (15, 456), (17, -789), (19, 1234),
                          (22, -1500), (24, 1750)):
        struct.pack_into("<h", raw, offset, value)
    raw[21] = 201
    raw[26:28] = bytes((0x5A, 1))
    targets = (
        (1, 25, 1161234567, 401234567, 1234),
        (2, 50, -1222345678, -355555555, 2345),
        (3, 75, 2147483647, -2147483648, 3456),
        (5, 99, -1, 0, 4567),
    )
    for index, values in enumerate(targets):
        offset = 28 + index * 12
        raw[offset:offset + 2] = bytes(values[:2])
        struct.pack_into("<iiH", raw, offset + 2, *values[2:])
    raw[76] = 0x9D
    struct.pack_into("<HHhhh", raw, 77, 640, 480, -4567, 1234, -2222)
    raw[87] = 4
    struct.pack_into("<H", raw, 88, 3210)
    raw[90] = 0x21
    struct.pack_into("<hhH", raw, 91, -1122, 3344, 27890)
    raw[97:99] = bytes((8, 2))
    struct.pack_into("<I", raw, 99, 0xFEDCBA98)
    raw[103] = sum(raw[3:103]) & 0xFF
    return bytes(raw)


EXPECTED = {
    "self_check": 2, "work_status": 0xA5, "track_status": 1,
    "pitch_angle": -123.45, "yaw_angle": 23.45, "gate_x": -321, "gate_y": 654,
    "gyro_pitch_rate": -1.23, "gyro_yaw_rate": 4.56,
    "pitch_misalignment": -7.89, "yaw_misalignment": 12.34,
    "tracking_confidence": 20.1, "pitch_los_rate": -15.0, "yaw_los_rate": 17.5,
    "status": 0x5A, "autonomous": 1,
    "target_type": [1, 2, 3, 5], "target_confidence": [.25, .5, .75, .99],
    "target_lon": [1161234567, -1222345678, 2147483647, -1],
    "target_lat": [401234567, -355555555, -2147483648, 0],
    "target_alt": [123.4, 234.5, 345.6, 456.7], "status2": 0x9D,
    "tracking_gate_w": 640, "tracking_gate_h": 480,
    "pitch_attitude": -45.67, "yaw_attitude": 12.34, "roll_attitude": -22.22,
    "tracking_target_type": 4, "laser_range": 321.0, "laser_update": 0x21,
    "aircraft_pitch": -11.22, "aircraft_roll": 33.44, "aircraft_yaw": 278.9,
    "ip_segment": 8, "ip_node": 2, "device_timestamp": 0xFEDCBA98,
}


class AishengBinaryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="px4-aisheng-binary-")
        cls.addClassCleanup(cls.temp.cleanup)
        directory = Path(cls.temp.name)
        header = directory / "uORB/topics/dyt_aisheng_telemetry.h"
        header.parent.mkdir(parents=True)
        types = {"uint8": "uint8_t", "uint16": "uint16_t", "uint32": "uint32_t",
                 "uint64": "uint64_t", "int16": "int16_t", "int32": "int32_t",
                 "float32": "float"}
        members, outputs, cls.names = [], [], []
        for kind, name in schema():
            if "[" in kind:
                base, count = kind.rstrip("]").split("[")
                members.append(f"{types[base]} {name}[{count}] {{}};")
                for index in range(int(count)):
                    outputs.append(f" << ' ' << +msg.{name}[{index}]")
                    cls.names.append(f"{name}[{index}]")
            else:
                members.append(f"{types[kind]} {name} {{}};")
                outputs.append(f" << ' ' << +msg.{name}")
                cls.names.append(name)
        header.write_text("#pragma once\n#include <cstdint>\nstruct dyt_aisheng_telemetry_s {\n"
                          + "\n".join(members) + "\n};\n")
        source = (ROOT / "AishengUdpBridge.cpp").read_text()
        start = source.index("\tvoid publish(dyt_aisheng_telemetry_s &message)")
        publish = source[start:source.index("\n\tuint16_t _port", start)]
        harness = r'''
#include "AishengBinaryParser.hpp"
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
#define PX4_ERR(...) fprintf(stderr, __VA_ARGS__)
uint64_t hrt_absolute_time() { return 424242; }
struct CapturePublisher {
    dyt_aisheng_telemetry_s message{};
    bool publish(const dyt_aisheng_telemetry_s &value) { message = value; return true; }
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
        dyt_aisheng_telemetry_s parsed{};
        bool ok = hex_ok && aisheng_udp::parse_frame(raw.data(), raw.size(), parsed);
        ProductionPublisher bridge;
        if (ok) bridge.publish(parsed);
        const auto &msg = bridge._publisher.message;
        std::cout << ok << ' ' << bridge._publications << std::setprecision(17)
OUTPUT_SOURCE << '\n';
    }
}
'''.replace("PUBLISH_SOURCE", publish).replace("OUTPUT_SOURCE", "\n".join(outputs))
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
        values = dict(zip(self.names, map(float, output[2:])))
        return bool(int(output[0])), int(output[1]), values

    def test_complete_frame_maps_every_protocol_field_and_px4_timestamp(self):
        ok, publications, message = self.parse(frame())
        self.assertTrue(ok)
        self.assertEqual(publications, 1)
        self.assertEqual(message["timestamp"], 424242)
        self.assertFalse(any(name.startswith("los_omega_") for name in message))
        for name, expected in EXPECTED.items():
            if isinstance(expected, list):
                for index, item in enumerate(expected):
                    self.assertAlmostEqual(message[f"{name}[{index}]"], item, places=4, msg=name)
            elif isinstance(expected, float):
                self.assertAlmostEqual(message[name], expected, places=4, msg=name)
            else:
                self.assertEqual(message[name], expected, name)

    def test_length_header_length_byte_checksum_and_json_are_rejected(self):
        valid = frame()
        variants = [b"", valid[:-1], valid + b"\0", bytes((0x54,)) + valid[1:],
                    valid[:2] + b"\x67" + valid[3:], b'{"self_check":1}']
        broken = bytearray(valid)
        broken[50] ^= 1
        variants.append(bytes(broken))
        for payload in variants:
            with self.subTest(size=len(payload), prefix=payload[:4]):
                ok, publications, _ = self.parse(payload)
                self.assertFalse(ok)
                self.assertEqual(publications, 0)


if __name__ == "__main__":
    unittest.main()
