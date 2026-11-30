#!/usr/bin/env python3
"""场景 02 的受控本机 HTTP 入口。"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import subprocess
import threading
from typing import Any


TARGET_TOPIC = "/scenario/02/target/command"
RADAR_TOPIC = "/scenario/02/radar/command"
PARTITION = "px4_scenario_02_rocket_two_axis_pod"
MAX_REQUEST_BODY_BYTES = 4 * 1024

# 仅暴露场景已有的模型与轨迹参数；最终地形净空由 target_manager 校验。
DEFAULT_TARGET_PROFILE = {
    "model": "xiaomotuo",
    "direction": "east_west",
    "speed_m_s": 40.0,
    "altitude_msl_m": 100.0,
    "distance_m": 2000.0,
}
TARGET_SPEED_RANGES = {
    "xiaomotuo": (25.0, 65.0),
    "xiaobianfu": (10.0, 30.0),
}
TARGET_DIRECTIONS = frozenset({"east_west", "northeast_45"})
TARGET_PROFILE_FIELDS = frozenset(DEFAULT_TARGET_PROFILE)
TARGET_DISTANCE_RANGE_M = (100.0, 10_000.0)
TARGET_ALTITUDE_RANGE_MSL_M = (1.0, 10_000.0)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def finite_number(value: object, field: str) -> tuple[float | None, str | None]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None, f"target_profile.{field} 必须是数值"
    number = float(value)
    if not math.isfinite(number):
        return None, f"target_profile.{field} 必须是有限数值"
    return number, None


def normalize_target_profile(value: object | None) -> tuple[dict[str, Any] | None, str | None]:
    """Validate the constrained control payload before publishing to Gazebo Transport."""
    if value is None:
        return dict(DEFAULT_TARGET_PROFILE), None
    if not isinstance(value, dict):
        return None, "target_profile 必须是对象"
    fields = set(value)
    unknown = sorted(fields - TARGET_PROFILE_FIELDS)
    missing = sorted(TARGET_PROFILE_FIELDS - fields)
    if unknown:
        return None, f"target_profile 包含不支持字段: {', '.join(unknown)}"
    if missing:
        return None, f"target_profile 缺少字段: {', '.join(missing)}"
    model = value.get("model")
    if not isinstance(model, str) or model not in TARGET_SPEED_RANGES:
        return None, "target_profile.model 仅支持 xiaomotuo 或 xiaobianfu"
    direction = value.get("direction")
    if not isinstance(direction, str) or direction not in TARGET_DIRECTIONS:
        return None, "target_profile.direction 仅支持 east_west 或 northeast_45"
    speed, error = finite_number(value.get("speed_m_s"), "speed_m_s")
    if error:
        return None, error
    altitude, error = finite_number(value.get("altitude_msl_m"), "altitude_msl_m")
    if error:
        return None, error
    distance, error = finite_number(value.get("distance_m"), "distance_m")
    if error:
        return None, error
    assert speed is not None and altitude is not None and distance is not None
    minimum_speed, maximum_speed = TARGET_SPEED_RANGES[model]
    if not minimum_speed <= speed <= maximum_speed:
        return None, f"target_profile.speed_m_s 对 {model} 必须在 {minimum_speed:g}～{maximum_speed:g} m/s"
    minimum_distance, maximum_distance = TARGET_DISTANCE_RANGE_M
    if not minimum_distance <= distance <= maximum_distance:
        return None, f"target_profile.distance_m 必须在 {minimum_distance:g}～{maximum_distance:g} m"
    minimum_altitude, maximum_altitude = TARGET_ALTITUDE_RANGE_MSL_M
    if not minimum_altitude <= altitude <= maximum_altitude:
        return None, f"target_profile.altitude_msl_m 必须在 {minimum_altitude:g}～{maximum_altitude:g} m"
    return {
        "model": model,
        "direction": direction,
        "speed_m_s": speed,
        "altitude_msl_m": altitude,
        "distance_m": distance,
    }, None


class ScenarioSupervisor:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.scenario_dir = args.px4_dir / "scenarios" / "02_rocket_two_axis_pod"
        self.lock = threading.Lock()
        self.ready = False
        self.detail = "尚未启动"
        self.target_requested = False
        self.target_profile: dict[str, Any] | None = None
        self.radar_requested = False
        self.resetting = False

    def _environment(self) -> dict[str, str]:
        import os

        environment = dict(os.environ)
        environment["PX4_GAZEBO_ASSETS_ROOT"] = str(self.args.assets_root)
        environment["GZ_PARTITION"] = PARTITION
        environment["GZ_IP"] = "127.0.0.1"
        return environment

    def _run_start(self) -> tuple[bool, str]:
        command = ["bash", str(self.scenario_dir / "start.sh"), "--target-control"]
        result = subprocess.run(command, capture_output=True, text=True, timeout=300, check=False, env=self._environment())
        output = (result.stdout + "\n" + result.stderr).strip()
        return result.returncode == 0, output[-1500:] or "场景启动命令结束"

    def start(self) -> tuple[bool, str]:
        with self.lock:
            if self.ready:
                return True, self.detail
            self.detail = "正在启动 PX4/Gazebo 场景"
        try:
            ok, detail = self._run_start()
        except subprocess.TimeoutExpired:
            ok, detail = False, "PX4/Gazebo 场景启动超时"
        with self.lock:
            self.ready = ok
            self.detail = "PX4/Gazebo 场景已就绪" if ok else detail
        return ok, self.detail

    def reset(self) -> None:
        with self.lock:
            if self.resetting:
                return
            self.resetting = True
            self.ready = False
            self.target_requested = False
            self.target_profile = None
            self.radar_requested = False
            self.detail = "正在重置 PX4/Gazebo 场景"
        threading.Thread(target=self._reset_worker, name="scenario-reset", daemon=True).start()

    def _reset_worker(self) -> None:
        try:
            subprocess.run(["bash", str(self.scenario_dir / "stop.sh")], capture_output=True, text=True,
                           timeout=45, check=False, env=self._environment())
            self.start()
        except subprocess.TimeoutExpired:
            with self.lock:
                self.ready = False
                self.detail = "停止旧 PX4/Gazebo 场景超时"
        finally:
            with self.lock:
                self.resetting = False

    def publish(self, topic: str, payload: dict[str, Any]) -> tuple[bool, str]:
        with self.lock:
            if not self.ready:
                return False, "PX4/Gazebo 场景尚未就绪"
        compact = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        escaped = compact.replace('"', '\\"')
        command = ["gz", "topic", "-t", topic, "-m", "gz.msgs.StringMsg", "-p", f'data: "{escaped}"']
        result = subprocess.run(command, capture_output=True, text=True, timeout=10, check=False, env=self._environment())
        if result.returncode != 0:
            return False, (result.stderr or result.stdout or "Gazebo Transport 发布失败")[-1000:]
        return True, "Gazebo Transport 命令已发布"

    def start_target(self, profile: dict[str, Any]) -> tuple[bool, str]:
        payload = {
            "command": "start",
            "model": profile["model"],
            "speed": profile["speed_m_s"],
            "altitude": profile["altitude_msl_m"],
            "distance": profile["distance_m"],
            "direction": profile["direction"],
        }
        ok, detail = self.publish(TARGET_TOPIC, payload)
        if ok:
            with self.lock:
                self.target_requested = True
                self.target_profile = dict(profile)
        return ok, detail

    def stop_target(self) -> tuple[bool, str]:
        ok, detail = self.publish(TARGET_TOPIC, {"command": "stop"})
        if ok:
            with self.lock:
                self.target_requested = False
                self.target_profile = None
        return ok, detail

    def status(self) -> dict[str, Any]:
        with self.lock:
            return {"ok": True, "timestamp": utc_now(), "scenario": {"ready": self.ready, "detail": self.detail, "resetting": self.resetting},
                    "target": {"requested": self.target_requested, "profile": self.target_profile}, "radar": {"requested": self.radar_requested}}


class Handler(BaseHTTPRequestHandler):
    supervisor: ScenarioSupervisor

    def log_message(self, format: str, *args: object) -> None:
        """不记录 HTTP 请求体。"""

    def send_json(self, status: HTTPStatus, payload: dict[str, Any]) -> None:
        raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def request_body(self) -> tuple[dict[str, Any] | None, str | None]:
        """Accept only a small JSON object; endpoint schemas validate its fields."""
        content_length = self.headers.get("Content-Length", "0")
        try:
            length = int(content_length)
        except ValueError:
            return None, "Content-Length 非法"
        if length < 0 or length > MAX_REQUEST_BODY_BYTES:
            return None, f"请求体不能超过 {MAX_REQUEST_BODY_BYTES} 字节"
        if length == 0:
            return {}, None
        try:
            value = json.loads(self.rfile.read(length).decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return None, "请求体必须是 JSON 对象"
        if not isinstance(value, dict):
            return None, "请求体必须是 JSON 对象"
        return value, None

    def do_GET(self) -> None:  # noqa: N802
        if self.path in {"/healthz", "/api/v1/status"}:
            self.send_json(HTTPStatus.OK, self.supervisor.status())
        else:
            self.send_json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "接口不存在"})

    def do_POST(self) -> None:  # noqa: N802
        body, error = self.request_body()
        if error:
            self.send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": error})
            return
        assert body is not None
        if self.path == "/api/v1/scenario/reset":
            if body:
                self.send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "场景重置不接受参数"})
                return
            self.supervisor.reset()
            self.send_json(HTTPStatus.ACCEPTED, {"ok": True, "detail": "场景重置已提交"})
            return
        if self.path == "/api/v1/target/start":
            if set(body) - {"target_profile"}:
                self.send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "靶机启动仅接受 target_profile"})
                return
            profile, error = normalize_target_profile(body.get("target_profile"))
            if error:
                self.send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": error})
                return
            assert profile is not None
            ok, detail = self.supervisor.start_target(profile)
            self.send_json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "detail": detail})
            return
        if self.path == "/api/v1/target/stop":
            if body:
                self.send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "靶机停止不接受参数"})
                return
            ok, detail = self.supervisor.stop_target()
            self.send_json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "detail": detail})
            return
        if self.path == "/api/v1/radar/start":
            if body:
                self.send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "雷达启动不接受参数"})
                return
            ok, detail = self.supervisor.publish(RADAR_TOPIC, {"command": "start", "rate_hz": self.supervisor.args.radar_scan_hz,
                                                                "station_address": f"{self.supervisor.args.radar_host}:{self.supervisor.args.radar_port}"})
            if ok:
                self.supervisor.radar_requested = True
            self.send_json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "detail": detail})
            return
        if self.path == "/api/v1/radar/stop":
            if body:
                self.send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": "雷达停止不接受参数"})
                return
            ok, detail = self.supervisor.publish(RADAR_TOPIC, {"command": "stop"})
            if ok:
                self.supervisor.radar_requested = False
            self.send_json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "detail": detail})
            return
        self.send_json(HTTPStatus.NOT_FOUND, {"ok": False, "error": "接口不存在"})


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8082)
    parser.add_argument("--px4-dir", type=Path, required=True)
    parser.add_argument("--assets-root", type=Path, required=True)
    parser.add_argument("--radar-host", default="127.0.0.1")
    parser.add_argument("--radar-port", type=int, default=7790)
    parser.add_argument("--radar-scan-hz", type=float, default=2.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    supervisor = ScenarioSupervisor(args)
    ok, detail = supervisor.start()
    if not ok:
        raise SystemExit(detail)
    Handler.supervisor = supervisor
    server = ThreadingHTTPServer((args.bind, args.port), Handler)
    try:
        server.serve_forever()
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
