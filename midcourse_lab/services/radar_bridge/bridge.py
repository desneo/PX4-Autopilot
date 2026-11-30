#!/usr/bin/env python3
"""雷达 UDP 代理与 gcs_sim 运行状态采集。

仿真雷达报文先进入本进程，再原样转发给现有 gcs_sim。这样不修改机载工程即可
记录每条 confirmed small_target 航迹的严格递增历史，同时 gcs_sim 仍是唯一的
友机过滤和 GcsTarget 发布实现。
"""

from __future__ import annotations

import argparse
from collections import defaultdict, deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import Any


STATISTICS_PATTERN = re.compile(
    r"雷达接收统计: UDP数据报=(?P<datagrams>\d+) "
    r"radar_tracks有效扫描=(?P<valid_scans>\d+) "
    r"无靶机输出扫描=(?P<empty_scans>\d+) 已发布靶机=(?P<published_targets>\d+)"
)

VEHICLE_STATE_PATTERN = re.compile(
    r"收到飞机状态: planeId=(?P<plane_id>\S+) "
    r"fcLinkState=(?P<fc_link_state>\S+) "
    r"flightMode=(?P<flight_mode>.*?) "
    r"voltage_v=(?P<voltage_v>\S+) "
    r"geoPos\.latitude=(?P<latitude>\S+) "
    r"geoPos\.longitude=(?P<longitude>\S+) "
    r"geoPos\.height=(?P<height>\S+) "
    r"geoPos\.altitude=(?P<altitude_msl_m>\S+)"
)
TASK_STATE_PATTERN = re.compile(
    r"收到任务状态: taskId=(?P<task_id>\S*) status=(?P<status>\S*) currentNode=(?P<current_node>.*)"
)
MAX_TRAJECTORY_SAMPLES = 300


def is_diagnostic_gcs_log(message: str) -> bool:
    """Return whether a gcs_sim log line must be retained in runtime state.

    VehicleState and TaskState are intentionally emitted at a high rate.  Writing
    the shared runtime JSON for every one of those lines can both flood a WSL
    mounted filesystem and race with the UDP receiver thread.  Statistics and
    warnings/errors are the lines needed by the control API and by diagnosis.
    """
    return (
        STATISTICS_PATTERN.search(message) is not None
        or "[warn]" in message
        or "[error]" in message
    )


def parse_vehicle_state_log(message: str) -> dict[str, Any] | None:
    """Extract the real plane state already reported by gcs_sim over Zenoh."""
    match = VEHICLE_STATE_PATTERN.search(message)
    if match is None:
        return None
    fields = match.groupdict()
    try:
        latitude = float(fields["latitude"])
        longitude = float(fields["longitude"])
        height = float(fields["height"])
        altitude_msl_m = float(fields["altitude_msl_m"])
        voltage_v = float(fields["voltage_v"])
    except (KeyError, TypeError, ValueError):
        return None
    if not fields["plane_id"] or not all(math.isfinite(value) for value in (latitude, longitude, height, altitude_msl_m, voltage_v)):
        return None
    return {
        "plane_id": fields["plane_id"],
        "fc_link_state": fields["fc_link_state"],
        "flight_mode": fields["flight_mode"],
        "voltage_v": voltage_v,
        "geo_position": {
            "latitude": latitude,
            "longitude": longitude,
            "height_m": height,
            "altitude_msl_m": altitude_msl_m,
        },
    }


def parse_task_state_log(message: str) -> dict[str, str] | None:
    """Extract TaskState emitted by the existing gcs_sim observer.

    This is not a synthetic confirmation: the state is published by the plane
    after it has received and scheduled the command.  It lets the control API
    distinguish a transport ACK from a task that has actually entered the
    onboard behaviour tree.
    """
    match = TASK_STATE_PATTERN.search(message)
    if match is None:
        return None
    fields = match.groupdict()
    task_id = fields["task_id"].strip()
    status = fields["status"].strip()
    current_node = fields["current_node"].strip()
    if not task_id or not status or status == "None":
        return None
    return {"task_id": task_id, "status": status, "current_node": current_node}


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


@dataclass
class TrackHistory:
    received_history_frames: int = 0
    last_timestamp_ms: int = 0
    last_seen_unix_ms: int = 0
    latitude: float | None = None
    longitude: float | None = None
    altitude_msl_m: float | None = None
    trajectory: deque[dict[str, Any]] = field(default_factory=lambda: deque(maxlen=MAX_TRAJECTORY_SAMPLES))

    def accept(self, timestamp_ms: int, now_ms: int, position: tuple[float, float, float]) -> None:
        if timestamp_ms > self.last_timestamp_ms:
            self.received_history_frames += 1
        else:
            self.received_history_frames = 1
            self.trajectory.clear()
        self.last_timestamp_ms = timestamp_ms
        self.last_seen_unix_ms = now_ms
        self.latitude, self.longitude, self.altitude_msl_m = position
        self.trajectory.append(
            {
                "timestamp_ms": timestamp_ms,
                "geo_position": {
                    "latitude": self.latitude,
                    "longitude": self.longitude,
                    "altitude_msl_m": self.altitude_msl_m,
                },
            }
        )


class Bridge:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.runtime_dir = args.runtime_dir
        self.status_path = self.runtime_dir / "radar-bridge.json"
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.status_write_lock = threading.Lock()
        self.histories: dict[str, TrackHistory] = defaultdict(TrackHistory)
        self.plane_trajectory: deque[dict[str, Any]] = deque(maxlen=MAX_TRAJECTORY_SAMPLES)
        self.last_plane_status_write_monotonic = 0.0
        self.last_task_status_write_monotonic = 0.0
        self.ingress_datagrams = 0
        self.ingress_errors = 0
        self.last_datagram_unix_ms = 0
        self.scan_rate_hz: float | None = None
        self.radar_position: dict[str, float] | None = None
        self.gcs_stats = {
            "alive": False,
            "datagrams": 0,
            "valid_scans": 0,
            "empty_scans": 0,
            "published_targets": 0,
            "last_log": "等待 gcs_sim 启动",
        }
        self.gcs_process: subprocess.Popen[str] | None = None

    def _snapshot(self) -> dict[str, Any]:
        with self.lock:
            targets = [
                {
                    "track_id": track_id,
                    "received_history_frames": history.received_history_frames,
                    "last_timestamp_ms": history.last_timestamp_ms,
                    "last_seen_unix_ms": history.last_seen_unix_ms,
                    "geo_position": {
                        "latitude": history.latitude,
                        "longitude": history.longitude,
                        "altitude_msl_m": history.altitude_msl_m,
                    },
                    "trajectory": list(history.trajectory),
                }
                for track_id, history in sorted(self.histories.items())
            ]
            return {
                "timestamp": utc_now(),
                "ingress": {
                    "ready": self.gcs_stats["alive"],
                    "datagrams": self.ingress_datagrams,
                    "errors": self.ingress_errors,
                    "last_datagram_unix_ms": self.last_datagram_unix_ms,
                    "scan_rate_hz": self.scan_rate_hz,
                },
                "gcs": {**self.gcs_stats, "plane_trajectory": list(self.plane_trajectory)},
                "radar_position": self.radar_position,
                "targets": targets,
            }

    def write_status(self) -> None:
        # `serve()` and `_consume_gcs_output()` both publish state.  They used
        # to share a fixed *.tmp path without synchronization: one thread could
        # rename it while the other was still writing, killing the stdout
        # consumer.  Once that consumer exits, gcs_sim eventually blocks on its
        # full stdout pipe and stops forwarding radar scans.
        with self.status_write_lock:
            self.runtime_dir.mkdir(parents=True, exist_ok=True)
            temporary = self.status_path.with_name(
                f".{self.status_path.name}.{os.getpid()}.{threading.get_ident()}.tmp"
            )
            temporary.write_text(
                json.dumps(self._snapshot(), ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            os.replace(temporary, self.status_path)

    def record_gcs_log(self, message: str) -> bool:
        """Update retained gcs_sim diagnostics and report whether to publish them."""
        plane = parse_vehicle_state_log(message)
        if plane is not None:
            received_unix_ms = int(time.time() * 1000)
            with self.lock:
                previous = self.gcs_stats.get("plane")
                if isinstance(previous, dict) and previous.get("plane_id") != plane["plane_id"]:
                    self.plane_trajectory.clear()
                plane["received_unix_ms"] = received_unix_ms
                self.gcs_stats["plane"] = plane
                self.plane_trajectory.append(
                    {
                        "timestamp_ms": received_unix_ms,
                        "geo_position": plane["geo_position"],
                    }
                )
                should_publish = time.monotonic() - self.last_plane_status_write_monotonic >= 0.5
                if should_publish:
                    self.last_plane_status_write_monotonic = time.monotonic()
            return should_publish
        task = parse_task_state_log(message)
        if task is not None:
            task["received_unix_ms"] = int(time.time() * 1000)
            with self.lock:
                self.gcs_stats["task"] = task
                should_publish = time.monotonic() - self.last_task_status_write_monotonic >= 0.5
                if should_publish:
                    self.last_task_status_write_monotonic = time.monotonic()
            return should_publish
        if not is_diagnostic_gcs_log(message):
            return False
        with self.lock:
            self.gcs_stats["last_log"] = message[-1000:]
            match = STATISTICS_PATTERN.search(message)
            if match:
                self.gcs_stats.update({key: int(value) for key, value in match.groupdict().items()})
        return True

    def start_gcs(self) -> None:
        command = [
            str(self.args.gcs_sim),
            "--plane-id",
            self.args.plane_id,
            "--sender-id",
            self.args.station_id,
            "--connect",
            self.args.zenoh_endpoint,
            "--radar-bind",
            "127.0.0.1",
            "--radar-port",
            str(self.args.forward_port),
            "--friendly-match-max-distance-m",
            "50",
            "--friendly-state-timeout-ms",
            "3000",
        ]
        env = dict(os.environ)
        env["LD_LIBRARY_PATH"] = "/opt/radar-bridge/lib"
        self.gcs_process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            env=env,
        )
        with self.lock:
            self.gcs_stats["alive"] = True
            self.gcs_stats["last_log"] = "gcs_sim 已启动，等待 Zenoh 与飞机状态"
        threading.Thread(target=self._consume_gcs_output, name="gcs-output", daemon=True).start()

    def _consume_gcs_output(self) -> None:
        assert self.gcs_process is not None and self.gcs_process.stdout is not None
        for line in self.gcs_process.stdout:
            message = line.strip()
            if not message:
                continue
            if self.record_gcs_log(message):
                self.write_status()
        return_code = self.gcs_process.wait()
        with self.lock:
            self.gcs_stats["alive"] = False
            self.gcs_stats["last_log"] = f"gcs_sim 已退出，退出码 {return_code}"
        self.write_status()
        if not self.stop_event.is_set():
            self.stop_event.set()

    @staticmethod
    def extract_tracks(payload: bytes) -> tuple[float | None, dict[str, float] | None, list[tuple[str, int, tuple[float, float, float]]]]:
        """提取可供中制导使用的真实雷达航迹，不改变原始 UDP 载荷。"""
        value = json.loads(payload.decode("utf-8"))
        if isinstance(value, str):
            value = json.loads(value)
        if not isinstance(value, dict) or value.get("type") != "radar_tracks":
            return None, None, []
        timestamp_ms = value.get("timestamp_ms")
        tracks = value.get("tracks")
        if not isinstance(timestamp_ms, int) or timestamp_ms <= 0 or not isinstance(tracks, list):
            return None, None, []
        rate = value.get("scan_rate_hz")
        scan_rate_hz = float(rate) if isinstance(rate, (int, float)) else None
        radar = value.get("radar")
        radar_position = None
        if isinstance(radar, dict):
            try:
                radar_position = {
                    "latitude": float(radar["latitude"]),
                    "longitude": float(radar["longitude"]),
                    "altitude_msl_m": float(radar["altitude_msl_m"]),
                }
            except (KeyError, TypeError, ValueError):
                radar_position = None
        accepted: list[tuple[str, int, tuple[float, float, float]]] = []
        for track in tracks:
            if not isinstance(track, dict):
                continue
            if track.get("state") != "confirmed" or track.get("classification") != "small_target":
                continue
            track_id = track.get("track_id")
            if not isinstance(track_id, (str, int)) or not str(track_id):
                continue
            try:
                position = (float(track["latitude"]), float(track["longitude"]), float(track["altitude_msl_m"]))
            except (KeyError, TypeError, ValueError):
                continue
            accepted.append((str(track_id), timestamp_ms, position))
        return scan_rate_hz, radar_position, accepted

    def serve(self) -> int:
        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        receiver.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        receiver.bind((self.args.listen_bind, self.args.listen_port))
        receiver.settimeout(0.5)
        forwarder = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.start_gcs()
        self.write_status()
        try:
            while not self.stop_event.is_set():
                try:
                    payload, _address = receiver.recvfrom(65535)
                except TimeoutError:
                    continue
                except OSError as error:
                    if self.stop_event.is_set():
                        break
                    print(f"雷达 UDP 接收失败: {error}", file=sys.stderr, flush=True)
                    return 2
                now_ms = int(time.time() * 1000)
                try:
                    scan_rate_hz, radar_position, tracks = self.extract_tracks(payload)
                    with self.lock:
                        self.ingress_datagrams += 1
                        self.last_datagram_unix_ms = now_ms
                        if scan_rate_hz is not None:
                            self.scan_rate_hz = scan_rate_hz
                        if radar_position is not None:
                            self.radar_position = radar_position
                        for track_id, timestamp_ms, position in tracks:
                            self.histories[track_id].accept(timestamp_ms, now_ms, position)
                except (UnicodeDecodeError, json.JSONDecodeError, ValueError, TypeError):
                    with self.lock:
                        self.ingress_errors += 1
                try:
                    forwarder.sendto(payload, ("127.0.0.1", self.args.forward_port))
                except OSError as error:
                    with self.lock:
                        self.ingress_errors += 1
                        self.gcs_stats["last_log"] = f"转发雷达 UDP 失败: {error}"
                self.write_status()
        finally:
            receiver.close()
            forwarder.close()
            if self.gcs_process is not None and self.gcs_process.poll() is None:
                self.gcs_process.terminate()
                try:
                    self.gcs_process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    self.gcs_process.kill()
        return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gcs-sim", type=Path, required=True)
    parser.add_argument("--runtime-dir", type=Path, required=True)
    parser.add_argument("--zenoh-endpoint", required=True)
    parser.add_argument("--listen-bind", default="127.0.0.1")
    parser.add_argument("--listen-port", type=int, required=True)
    parser.add_argument("--forward-port", type=int, required=True)
    parser.add_argument("--plane-id", default="uav1")
    parser.add_argument("--station-id", default="LAB")
    args = parser.parse_args()
    for field in ("listen_port", "forward_port"):
        if not 1 <= getattr(args, field) <= 65535:
            parser.error(f"{field} 必须在 1～65535 范围内")
    return args


def main() -> int:
    bridge = Bridge(parse_args())

    def request_stop(_signum: int, _frame: Any) -> None:
        bridge.stop_event.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    return bridge.serve()


if __name__ == "__main__":
    raise SystemExit(main())
