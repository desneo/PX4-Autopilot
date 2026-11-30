#!/usr/bin/env python3
"""单机中制导试验台控制 API。"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
import os
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import subprocess
import threading
import time
from typing import Any
from urllib.error import URLError
from urllib.parse import parse_qs, urlparse
from urllib.request import Request, urlopen


SIMULATOR_REQUEST_TIMEOUT_SECONDS = 15
MAX_LOG_CHUNK_BYTES = 128 * 1024
PLANE_STATE_TIMEOUT_MS = 3_000
SCENARIO_STABILIZATION_SECONDS = 8
SENSOR_STABILIZATION_SECONDS = 3
REQUIRED_CONSECUTIVE_PROBES = 2
PRE_DISPATCH_STABILIZATION_SECONDS = 2
TASK_ACCEPTANCE_TIMEOUT_SECONDS = 15
PROGRESS_LOG_INTERVAL_SECONDS = 5
CONTROL_SESSION_SETTLE_MS = 1_500
MAX_ACTION_BODY_BYTES = 4 * 1024

# 靶机参数是控制台可以影响场景的唯一入口。此处的范围与场景 target_manager
# 保持一致；场景端仍会依据实际地形做最后的最低安全高度校验。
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


def read_json(path: Path) -> dict[str, Any] | None:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (FileNotFoundError, json.JSONDecodeError, OSError):
        return None
    return value if isinstance(value, dict) else None


def write_json(path: Path, value: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    os.replace(temporary, path)


def read_topology(runtime_dir: Path) -> tuple[dict[str, Any] | None, str | None]:
    value = read_json(runtime_dir / "topology.json")
    if value is None:
        return None, "未找到或无法读取运行时拓扑；请在宿主机执行 labctl.py render"
    return value, None


def component(ready: bool, detail: str) -> dict[str, Any]:
    return {"ready": ready, "detail": detail}


def finite_number(value: object, field: str) -> tuple[float | None, str | None]:
    """Parse one JSON number without accepting booleans, NaN or infinity."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None, f"target_profile.{field} 必须是数值"
    number = float(value)
    if not math.isfinite(number):
        return None, f"target_profile.{field} 必须是有限数值"
    return number, None


def normalize_target_profile(value: object | None) -> tuple[dict[str, Any] | None, str | None]:
    """Validate the browser contract before it can reach Gazebo Transport."""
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


def start_target_profile_from_request(payload: dict[str, Any]) -> tuple[dict[str, Any] | None, str | None]:
    """Validate the public start_midcourse body, including its outer envelope."""
    unknown = sorted(set(payload) - {"target_profile"})
    if unknown:
        return None, f"启动中制导仅接受 target_profile: {', '.join(unknown)}"
    return normalize_target_profile(payload.get("target_profile"))


def radar_local_position(target: dict[str, Any], radar: dict[str, Any] | None) -> dict[str, float] | None:
    """只从真实位置计算相对雷达的北东天坐标。"""
    position = target.get("geo_position")
    if not isinstance(position, dict) or not isinstance(radar, dict):
        return None
    try:
        latitude = float(position["latitude"])
        longitude = float(position["longitude"])
        origin_latitude = float(radar["latitude"])
        origin_longitude = float(radar["longitude"])
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(value) for value in (latitude, longitude, origin_latitude, origin_longitude)):
        return None
    north = math.radians(latitude - origin_latitude) * 6_371_000.0
    east = math.radians(longitude - origin_longitude) * 6_371_000.0 * math.cos(math.radians(origin_latitude))
    up = 0.0
    try:
        altitude_msl_m = float(position.get("altitude_msl_m", position.get("altitude")))
        origin_altitude_msl_m = float(radar["altitude_msl_m"])
        if math.isfinite(altitude_msl_m) and math.isfinite(origin_altitude_msl_m):
            up = altitude_msl_m - origin_altitude_msl_m
    except (KeyError, TypeError, ValueError):
        pass
    return {"north_m": north, "east_m": east, "up_m": up}


def radar_local_trajectory(samples: object, radar: dict[str, Any] | None) -> list[dict[str, float]]:
    """将真实轨迹逐点换算为控制台所需的本地三维坐标。"""
    if not isinstance(samples, list):
        return []
    result: list[dict[str, float]] = []
    for sample in samples:
        if not isinstance(sample, dict):
            continue
        position = radar_local_position(sample, radar)
        if position is not None:
            result.append(position)
    return result


class SimulatorClient:
    def __init__(self, base_url: str):
        self.base_url = base_url.rstrip("/")

    def request(
        self, path: str, method: str = "GET", payload: dict[str, Any] | None = None
    ) -> tuple[dict[str, Any] | None, str | None]:
        raw_payload = None
        if method == "POST":
            raw_payload = json.dumps(payload or {}, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
        request = Request(
            f"{self.base_url}{path}",
            data=raw_payload,
            method=method,
            headers={"Content-Type": "application/json"} if method == "POST" else {},
        )
        try:
            # 场景重置时 Gazebo/PX4 会短暂占满 WSL 的 CPU 调度时间。
            # 该控制请求不在实时数据通路上，使用比默认 3 秒更宽的时限，
            # 避免场景实际上正在恢复时被过早标记为任务失败。
            with urlopen(request, timeout=SIMULATOR_REQUEST_TIMEOUT_SECONDS) as response:
                value = json.loads(response.read().decode("utf-8"))
        except (URLError, TimeoutError, json.JSONDecodeError, OSError) as error:
            return None, f"仿真控制服务不可用: {error}"
        if not isinstance(value, dict):
            return None, "仿真控制服务返回了非法响应"
        if not value.get("ok", False):
            return value, str(value.get("error", "仿真控制请求失败"))
        return value, None

    def status(self) -> tuple[dict[str, Any] | None, str | None]:
        return self.request("/api/v1/status")

    def post(self, path: str, payload: dict[str, Any] | None = None) -> tuple[dict[str, Any] | None, str | None]:
        return self.request(path, method="POST", payload=payload)


class GcsClient:
    def __init__(self, executable: Path, library_dir: Path, endpoint: str, plane_id: str, station_id: str):
        self.executable = executable
        self.library_dir = library_dir
        self.endpoint = endpoint
        self.plane_id = plane_id
        self.station_id = station_id

    def available(self) -> bool:
        return self.executable.is_file() and os.access(self.executable, os.X_OK)

    def run(self, action: str | None = None, timeout_seconds: int = 8, target_track_id: str = "") -> tuple[bool, str]:
        if not self.available():
            return False, f"未找到 gcs_sim: {self.executable}"
        command = [str(self.executable), "--plane-id", self.plane_id, "--sender-id", self.station_id,
                   "--connect", self.endpoint, "--no-radar-udp", "--listen-seconds", "1",
                   "--ack-timeout-ms", "2500"]
        if action == "anti_uav":
            command.extend(["--anti-uav", "--task-id", "midcourse-lab", "--target-track-id", target_track_id])
        elif action == "stop_task":
            command.extend(["--stop-task", "--task-id", "midcourse-lab"])
        elif action in {"arm", "takeoff", "hover", "rtl", "land"}:
            command.append(f"--{action}")
            if action == "takeoff":
                command.extend(["--takeoff-height", "30"])
        elif action is not None:
            return False, f"不支持的机载动作: {action}"
        if action is not None:
            # Zenoh 的新 session 在其订阅/发布者刚声明时可能尚未完成路由匹配。
            # 对控制消息先等待一小段确定的稳定期，避免单次 TaskInfo 被无订阅路径丢弃。
            command.extend(["--control-settle-ms", str(CONTROL_SESSION_SETTLE_MS)])
        environment = dict(os.environ)
        environment["LD_LIBRARY_PATH"] = str(self.library_dir)
        try:
            result = subprocess.run(command, capture_output=True, text=True, timeout=timeout_seconds,
                                    check=False, env=environment)
        except subprocess.TimeoutExpired:
            return False, "等待机载确认超时"
        output = (result.stdout + "\n" + result.stderr).strip()
        if result.returncode != 0:
            return False, output[-1000:] or f"gcs_sim 退出码 {result.returncode}"
        return True, output[-1000:] or "机载命令已确认"


class MissionCoordinator:
    def __init__(self, runtime_dir: Path, simulator: SimulatorClient, gcs: GcsClient):
        self.runtime_dir = runtime_dir
        self.simulator = simulator
        self.gcs = gcs
        self.lock = threading.Lock()
        self.worker: threading.Thread | None = None
        self.operation_id = 0
        self.cancel_event: threading.Event | None = None
        self.last_progress_log_monotonic = 0.0
        previous = self.state()
        if previous.get("state") == "preparing":
            # 准备流程由本进程内的后台线程驱动，控制服务重启后无法续跑。
            # 不得继续向页面展示旧进度，否则新 radar-bridge 已从零计数，
            # 页面却会永久停留在上一轮的 preparing 状态。
            self.update("idle", "控制服务已重启，上一轮准备流程已中断，请重新启动中制导", emit=False)
            self.trace("检测到上一轮未完成的准备流程，已恢复为空闲状态")

    @property
    def state_path(self) -> Path:
        return self.runtime_dir / "mission.json"

    def state(self) -> dict[str, Any]:
        return read_json(self.state_path) or {"state": "idle", "detail": "等待一键启动", "updated_at": utc_now()}

    @staticmethod
    def trace(detail: str) -> None:
        """Emit one operator-readable preparation event into docker logs."""
        print(f"[midcourse-control] {utc_now()} {detail}", flush=True)

    def update(self, state: str, detail: str, *, emit: bool = True, **extra: Any) -> None:
        # 准备流程会持续更新帧数，不能因此丢失本次任务使用的靶机配置。
        previous = self.state()
        preserved = {"target_profile": previous["target_profile"]} if "target_profile" in previous else {}
        preserved.update(extra)
        write_json(self.state_path, {"state": state, "detail": detail, "updated_at": utc_now(), **preserved})
        if emit:
            self.trace(f"状态={state}; {detail}")

    def progress(self, detail: str, **extra: Any) -> None:
        """Keep the UI current while making command-line progress readable, not noisy."""
        self.update("preparing", detail, emit=False, **extra)
        now = time.monotonic()
        if now - self.last_progress_log_monotonic >= PROGRESS_LOG_INTERVAL_SECONDS:
            self.last_progress_log_monotonic = now
            self.trace(detail)

    def operation_active(self, operation_id: int) -> bool:
        with self.lock:
            return self.operation_id == operation_id and self.cancel_event is not None and not self.cancel_event.is_set()

    def update_for_operation(self, operation_id: int, state: str, detail: str, *, emit: bool = True, **extra: Any) -> bool:
        """Prevent a cancelled worker from overwriting a newer stop/reset state."""
        with self.lock:
            if self.operation_id != operation_id or self.cancel_event is None or self.cancel_event.is_set():
                return False
            self.update(state, detail, emit=emit, **extra)
        return True

    def progress_for_operation(self, operation_id: int, detail: str, **extra: Any) -> bool:
        if not self.update_for_operation(operation_id, "preparing", detail, emit=False, **extra):
            return False
        now = time.monotonic()
        if now - self.last_progress_log_monotonic >= PROGRESS_LOG_INTERVAL_SECONDS:
            self.last_progress_log_monotonic = now
            self.trace(detail)
        return True

    def visible_wait_for_operation(self, operation_id: int, stage: str, seconds: int) -> bool:
        """Delay explicitly after a topology transition and remain cancellable."""
        for elapsed in range(seconds):
            remaining = seconds - elapsed
            if not self.progress_for_operation(operation_id, f"{stage}：还需等待 {remaining} 秒"):
                return False
            assert self.cancel_event is not None
            if self.cancel_event.wait(1):
                return False
        return self.update_for_operation(operation_id, "preparing", f"{stage}：完成")

    def cancel_preparation(self) -> tuple[bool, str]:
        """Invalidate the in-flight worker before issuing an external stop/reset command."""
        with self.lock:
            active = self.worker is not None and self.worker.is_alive()
            if self.cancel_event is not None:
                self.cancel_event.set()
            self.operation_id += 1
            return active, self.state().get("state", "idle")

    def start(self, required_frames: int, target_profile: dict[str, Any]) -> tuple[bool, str]:
        with self.lock:
            if self.worker is not None and self.worker.is_alive():
                return False, "中制导准备流程正在执行"
            self.operation_id += 1
            operation_id = self.operation_id
            self.cancel_event = threading.Event()
            self.last_progress_log_monotonic = 0.0
            self.update("preparing", "阶段 1/6：正在重置仿真场景", target_profile=target_profile)
            self.worker = threading.Thread(target=self._prepare_and_start, args=(required_frames, target_profile, operation_id),
                                           name="midcourse-prepare", daemon=True)
            self.worker.start()
        return True, "已开始准备中制导闭环"

    def stop(self) -> tuple[bool, str]:
        preparing, previous_state = self.cancel_preparation()
        self.trace("请求停止机载任务")
        ok, detail = self.gcs.run("stop_task")
        if ok:
            result = "已取消准备流程并停止机载任务" if preparing else "机载任务已停止"
            self.update("stopped", f"{result}；{detail}")
            return True, f"{result}；{detail}"
        if preparing and previous_state == "preparing":
            detail = f"准备流程已取消；机载停止命令未确认：{detail}"
            self.update("stopped", detail)
            return True, detail
        self.update("failed", f"停止机载任务失败：{detail}")
        return False, detail

    def reset_scenario(self) -> tuple[bool, str]:
        """Cancel any pending dispatch, stop a running task, then reset the isolated simulator."""
        preparing, previous_state = self.cancel_preparation()
        stop_detail = ""
        if preparing or previous_state == "running":
            self.trace("场景重置前请求停止机载任务")
            stopped, stop_detail = self.gcs.run("stop_task")
            if not stopped:
                stop_detail = f"机载停止命令未确认：{stop_detail}"
        _, error = self.simulator.post("/api/v1/scenario/reset")
        if error:
            self.update("failed", f"场景重置失败：{error}", target_profile=None)
            return False, error
        details = ["场景重置已提交"]
        if preparing:
            details.insert(0, "已取消中制导准备流程")
        if stop_detail:
            details.append(stop_detail)
        detail = "；".join(details)
        self.update("idle", detail, target_profile=None)
        return True, detail

    def _bridge(self) -> dict[str, Any]:
        return read_json(self.runtime_dir / "radar-bridge.json") or {}

    @staticmethod
    def task_state(bridge: dict[str, Any]) -> dict[str, Any] | None:
        gcs = bridge.get("gcs")
        if not isinstance(gcs, dict):
            return None
        task = gcs.get("task")
        return task if isinstance(task, dict) else None

    def fresh_plane_state(self, bridge: dict[str, Any]) -> tuple[bool, int | None, str]:
        """Confirm a live plane through the bridge's continuous VehicleState stream.

        A short-lived gcs_sim process can query before Zenoh has discovered the
        plane's queryable, producing a false negative even while the permanent
        radar bridge receives normal VehicleState traffic.  The latter is both
        fresher and proves the flight-control link state, so use it as the
        start gate after a scenario reset.
        """
        gcs = bridge.get("gcs")
        plane = gcs.get("plane") if isinstance(gcs, dict) else None
        if not isinstance(plane, dict):
            return False, None, "尚未从 radar-bridge 收到 VehicleState"
        if plane.get("plane_id") != self.gcs.plane_id:
            return False, None, f"VehicleState 飞机 ID 不匹配：{plane.get('plane_id', '<空>')}"
        received_unix_ms = plane.get("received_unix_ms")
        if not isinstance(received_unix_ms, int):
            return False, None, "VehicleState 缺少接收时间"
        age_ms = int(time.time() * 1000) - received_unix_ms
        if age_ms < 0 or age_ms > PLANE_STATE_TIMEOUT_MS:
            return False, received_unix_ms, f"VehicleState 已过期：{max(age_ms, 0)} ms"
        fc_link_state = str(plane.get("fc_link_state", "unknown"))
        if fc_link_state.lower() != "connected":
            return False, received_unix_ms, f"飞控链路状态={fc_link_state}"
        flight_mode = str(plane.get("flight_mode", "未知"))
        return True, received_unix_ms, f"fcLinkState=connected，flightMode={flight_mode}，状态新鲜 {age_ms} ms"

    @staticmethod
    def eligible_history(bridge: dict[str, Any]) -> tuple[int, str | None]:
        targets = bridge.get("targets")
        if not isinstance(targets, list):
            return 0, None
        best_frames, best_track = 0, None
        for target in targets:
            if not isinstance(target, dict):
                continue
            frames, track_id = target.get("received_history_frames"), target.get("track_id")
            if isinstance(frames, int) and frames > best_frames and isinstance(track_id, str):
                best_frames, best_track = frames, track_id
        return best_frames, best_track

    def _prepare_and_start(self, required_frames: int, target_profile: dict[str, Any], operation_id: int) -> None:
        _, error = self.simulator.post("/api/v1/scenario/reset")
        if not self.operation_active(operation_id):
            return
        if error:
            self.update_for_operation(operation_id, "failed", error)
            return
        deadline = time.monotonic() + 120
        while time.monotonic() < deadline:
            if not self.operation_active(operation_id):
                return
            status, error = self.simulator.status()
            if error is None and isinstance(status, dict) and status.get("scenario", {}).get("ready"):
                break
            if not self.progress_for_operation(operation_id, f"阶段 1/6：等待 PX4/Gazebo 场景就绪；{error or '场景仍在恢复'}"):
                return
            assert self.cancel_event is not None
            if self.cancel_event.wait(1):
                return
        else:
            self.update_for_operation(operation_id, "failed", "等待 PX4/Gazebo 场景就绪超时")
            return
        if not self.update_for_operation(operation_id, "preparing", "阶段 2/6：场景已就绪，进入 PX4/Gazebo 稳定期"):
            return
        if not self.visible_wait_for_operation(operation_id, "阶段 2/6：PX4/Gazebo 稳定期", SCENARIO_STABILIZATION_SECONDS):
            return
        before = self._bridge().get("gcs", {})
        baseline = before.get("valid_scans", 0) if isinstance(before, dict) else 0
        if not self.update_for_operation(operation_id, "preparing", "阶段 3/6：启动靶机与雷达"):
            return
        for path, payload in (
            ("/api/v1/target/start", {"target_profile": target_profile}),
            ("/api/v1/radar/start", None),
        ):
            _, error = self.simulator.post(path, payload)
            if not self.operation_active(operation_id):
                return
            if error:
                self.update_for_operation(operation_id, "failed", error)
                return
        if not self.visible_wait_for_operation(operation_id, "阶段 3/6：靶机与雷达稳定期", SENSOR_STABILIZATION_SECONDS):
            return
        deadline = time.monotonic() + max(90, required_frames * 8)
        plane_confirmations = 0
        last_plane_state_timestamp: int | None = None
        last_plane_detail = "尚未收到 VehicleState"
        if not self.update_for_operation(operation_id, "preparing", "阶段 4/6：等待真实雷达历史，并确认机载实时状态"):
            return
        while time.monotonic() < deadline:
            if not self.operation_active(operation_id):
                return
            bridge = self._bridge()
            frames, track_id = self.eligible_history(bridge)
            gcs = bridge.get("gcs", {})
            valid_scans = gcs.get("valid_scans", 0) if isinstance(gcs, dict) else 0
            plane_ready, plane_timestamp, last_plane_detail = self.fresh_plane_state(bridge)
            if not plane_ready:
                plane_confirmations = 0
                last_plane_state_timestamp = None
            elif plane_timestamp is not None and plane_timestamp != last_plane_state_timestamp:
                plane_confirmations += 1
                last_plane_state_timestamp = plane_timestamp
                self.trace(
                    f"阶段 4/6：收到新鲜 VehicleState，连续确认 "
                    f"{plane_confirmations}/{REQUIRED_CONSECUTIVE_PROBES}；{last_plane_detail}"
                )
            scans_since_baseline = max(0, valid_scans - baseline)
            detail = (
                f"阶段 4/6：真实雷达历史 {frames}/{required_frames} 帧；"
                f"桥接有效扫描 {scans_since_baseline}/{required_frames}；"
                f"VehicleState 连续确认 {plane_confirmations}/{REQUIRED_CONSECUTIVE_PROBES}"
            )
            if not self.progress_for_operation(operation_id, detail, received_history_frames=frames, track_id=track_id):
                return
            if (
                frames >= required_frames
                and valid_scans >= baseline + required_frames
                and plane_confirmations >= REQUIRED_CONSECUTIVE_PROBES
            ):
                if not self.update_for_operation(
                    operation_id,
                    "preparing",
                    f"阶段 5/6：所有门槛已满足，锁定目标 {track_id}，下发前稳定 {PRE_DISPATCH_STABILIZATION_SECONDS} 秒",
                    received_history_frames=frames,
                    track_id=track_id,
                ):
                    return
                if not self.visible_wait_for_operation(operation_id, "阶段 5/6：下发前稳定期", PRE_DISPATCH_STABILIZATION_SECONDS):
                    return
                if not self.update_for_operation(operation_id, "preparing", f"阶段 6/6：正在下发 AntiUav，目标={track_id}",
                                                 received_history_frames=frames, track_id=track_id):
                    return
                ok, command_detail = self.gcs.run("anti_uav", target_track_id=track_id or "")
                self.trace(f"阶段 6/6：AntiUav ACK {'成功' if ok else '失败'}；{command_detail}")
                if not self.operation_active(operation_id):
                    return
                if not ok:
                    self.update_for_operation(operation_id, "failed", f"AntiUav 下发未获确认：{command_detail}",
                                              received_history_frames=frames, track_id=track_id)
                    return
                acceptance_deadline = time.monotonic() + TASK_ACCEPTANCE_TIMEOUT_SECONDS
                while time.monotonic() < acceptance_deadline:
                    if not self.operation_active(operation_id):
                        return
                    task = self.task_state(self._bridge())
                    if task and task.get("task_id") == "midcourse-lab":
                        status = str(task.get("status", "未知"))
                        current_node = str(task.get("current_node", "")) or "待进入节点"
                        self.update_for_operation(
                            operation_id,
                            "running",
                            f"机载任务已确认：TaskState={status}，currentNode={current_node}",
                            received_history_frames=frames,
                            track_id=track_id,
                        )
                        return
                    if not self.progress_for_operation(operation_id, "阶段 6/6：已收到 AntiUav ACK，等待机载 TaskState 确认",
                                                       received_history_frames=frames, track_id=track_id):
                        return
                    assert self.cancel_event is not None
                    if self.cancel_event.wait(1):
                        return
                self.update_for_operation(operation_id, "failed", "AntiUav 已收到 ACK，但 15 秒内未观察到机载 TaskState；请检查 plane 日志",
                                          received_history_frames=frames, track_id=track_id)
                return
            assert self.cancel_event is not None
            if self.cancel_event.wait(1):
                return
        self.update_for_operation(
            operation_id,
            "failed",
            "阶段 4/6 超时："
            f"目标历史 {frames}/{required_frames}，桥接有效扫描 {max(0, valid_scans - baseline)}/{required_frames}，"
            f"VehicleState 连续确认 {plane_confirmations}/{REQUIRED_CONSECUTIVE_PROBES}；最后状态：{last_plane_detail}",
            received_history_frames=frames,
            track_id=track_id,
        )


class Service:
    def __init__(self, runtime_dir: Path, simulator_url: str, gcs: GcsClient):
        self.runtime_dir = runtime_dir
        self.simulator = SimulatorClient(simulator_url)
        self.gcs = gcs
        self.mission = MissionCoordinator(runtime_dir, self.simulator, gcs)

    def plane_log(self, cursor: int, limit: int) -> dict[str, Any]:
        """读取机载 stdout/stderr 的增量尾部，不接受客户端指定路径。"""
        path = self.runtime_dir / "logs" / "plane-uav1" / "plane.console.log"
        limit = max(1_024, min(limit, MAX_LOG_CHUNK_BYTES))
        cursor = max(0, cursor)
        try:
            size = path.stat().st_size
        except OSError:
            return {"available": False, "cursor": 0, "text": "", "truncated": False}
        truncated = cursor > size
        if truncated:
            cursor = 0
        if cursor == 0 and size > limit:
            cursor = size - limit
            truncated = True
        try:
            with path.open("rb") as stream:
                stream.seek(cursor)
                raw = stream.read(limit)
        except OSError:
            return {"available": False, "cursor": 0, "text": "", "truncated": False}
        return {
            "available": True,
            "cursor": cursor + len(raw),
            "text": raw.decode("utf-8", errors="replace"),
            "truncated": truncated,
        }

    def build_status(self) -> dict[str, Any]:
        topology, error = read_topology(self.runtime_dir)
        if error:
            return {"timestamp": utc_now(), "phase": "configuration_error", "components": {"runtime": component(False, error)},
                    "actions": {}, "task": {"state": "unknown", "detail": error}, "target_profile": None,
                    "aircraft": [], "targets": []}
        assert topology is not None
        simulator_status, simulator_error = self.simulator.status()
        scenario = simulator_status.get("scenario", {}) if isinstance(simulator_status, dict) else {}
        simulator_target = simulator_status.get("target", {}) if isinstance(simulator_status, dict) else {}
        simulator_ready = bool(isinstance(scenario, dict) and scenario.get("ready"))
        bridge = read_json(self.runtime_dir / "radar-bridge.json") or {}
        ingress = bridge.get("ingress", {}) if isinstance(bridge.get("ingress"), dict) else {}
        gcs = bridge.get("gcs", {}) if isinstance(bridge.get("gcs"), dict) else {}
        frames, track_id = MissionCoordinator.eligible_history(bridge)
        mission = self.mission.state()
        mission_profile = mission.get("target_profile")
        simulator_profile = simulator_target.get("profile") if isinstance(simulator_target, dict) else None
        target_profile = mission_profile if isinstance(mission_profile, dict) else simulator_profile
        required_frames = topology.get("required_history_frames", 20)
        bridge_ready = bool(ingress.get("ready"))
        records = bridge.get("targets") if isinstance(bridge.get("targets"), list) else []
        radar_position = bridge.get("radar_position") if isinstance(bridge.get("radar_position"), dict) else None
        targets = [
            {"track_id": item.get("track_id", "unknown"), "history_frames": item.get("received_history_frames", 0),
             "position": radar_local_position(item, radar_position),
             "trajectory": radar_local_trajectory(item.get("trajectory"), radar_position)}
            for item in records if isinstance(item, dict)
        ]
        plane_state = gcs.get("plane") if isinstance(gcs.get("plane"), dict) else None
        received_unix_ms = plane_state.get("received_unix_ms") if isinstance(plane_state, dict) else 0
        plane_fresh = (
            isinstance(received_unix_ms, int)
            and 0 <= int(time.time() * 1000) - received_unix_ms <= PLANE_STATE_TIMEOUT_MS
        )
        plane_position = radar_local_position(plane_state, radar_position) if isinstance(plane_state, dict) else None
        plane_trajectory = radar_local_trajectory(gcs.get("plane_trajectory"), radar_position)
        aircraft = []
        for item in topology.get("aircraft", []):
            if not isinstance(item, dict):
                continue
            plane_id = item.get("plane_id", "unknown")
            has_live_state = isinstance(plane_state, dict) and plane_state.get("plane_id") == plane_id and plane_fresh
            aircraft.append(
                {
                    "plane_id": plane_id,
                    "mavlink": item.get("mavlink", ""),
                    "state": plane_state.get("fc_link_state", "unknown") if has_live_state else "unprobed",
                    "flight_mode": plane_state.get("flight_mode") if has_live_state else None,
                    "voltage_v": plane_state.get("voltage_v") if has_live_state else None,
                    "position": plane_position if has_live_state else None,
                    "trajectory": plane_trajectory if has_live_state else [],
                }
            )
        phase = mission.get("state", "idle")
        if phase == "idle" and simulator_ready and bridge_ready:
            phase = "ready"
        return {
            "timestamp": utc_now(), "phase": phase,
            "components": {
                "runtime": component(True, "运行时拓扑已加载"),
                "simulator": component(simulator_ready, "PX4/Gazebo 已就绪" if simulator_ready else simulator_error or str(scenario.get("detail", "等待 PX4/Gazebo"))),
                "zenoh": component(bridge_ready, "由 gcs_sim 已建立连接" if bridge_ready else str(gcs.get("last_log", "等待 gcs_sim"))),
                "radar": component(bridge_ready and bool(ingress.get("last_datagram_unix_ms")), f"真实 UDP 数据报 {ingress.get('datagrams', 0)}，桥接有效扫描 {gcs.get('valid_scans', 0)}"),
                "plane": component(
                    plane_fresh,
                    "已接收实时 VehicleState" if plane_fresh else "等待实时 VehicleState",
                ),
            },
            "actions": {"start_midcourse": simulator_ready and bridge_ready and self.gcs.available(),
                        "stop_task": self.gcs.available(), "aircraft_command": simulator_ready and self.gcs.available(),
                        "reset_scenario": simulator_ready, "spawn_target": simulator_ready, "reset_target": simulator_ready,
                        "radar_start": simulator_ready, "radar_stop": simulator_ready, "configure_radar": False},
            "task": {"state": mission.get("state", "idle"), "detail": mission.get("detail", "等待一键启动"),
                     "required_history_frames": required_frames, "received_history_frames": mission.get("received_history_frames", frames),
                     "track_id": mission.get("track_id", track_id), "target_profile": target_profile},
            "target_profile": target_profile,
            "radar": {"scan_hz": ingress.get("scan_rate_hz"), "valid_scans": gcs.get("valid_scans", 0)},
            "aircraft": aircraft,
            "targets": targets,
        }

    def action(self, name: str, payload: dict[str, Any] | None = None) -> tuple[HTTPStatus, dict[str, Any]]:
        payload = payload or {}
        topology, error = read_topology(self.runtime_dir)
        if error:
            return HTTPStatus.CONFLICT, {"error": error, "timestamp": utc_now()}
        assert topology is not None
        if name == "start_midcourse":
            target_profile, error = start_target_profile_from_request(payload)
            if error:
                return HTTPStatus.BAD_REQUEST, {"ok": False, "error": error, "timestamp": utc_now()}
            assert target_profile is not None
            ok, detail = self.mission.start(int(topology.get("required_history_frames", 20)), target_profile)
            return (HTTPStatus.ACCEPTED if ok else HTTPStatus.CONFLICT), {"ok": ok, "detail": detail, "timestamp": utc_now()}
        if payload:
            return HTTPStatus.BAD_REQUEST, {"ok": False, "error": f"动作 {name} 不接受参数", "timestamp": utc_now()}
        if name == "stop_task":
            ok, detail = self.mission.stop()
            return (HTTPStatus.OK if ok else HTTPStatus.CONFLICT), {"ok": ok, "detail": detail, "timestamp": utc_now()}
        if name == "reset_scenario":
            ok, detail = self.mission.reset_scenario()
            return (HTTPStatus.ACCEPTED if ok else HTTPStatus.CONFLICT), {"ok": ok, "detail": detail, "timestamp": utc_now()}
        simulator_actions = {"spawn_target": "/api/v1/target/start",
                             "reset_target": "/api/v1/target/stop", "radar_start": "/api/v1/radar/start",
                             "radar_stop": "/api/v1/radar/stop"}
        if name in simulator_actions:
            value, error = self.simulator.post(simulator_actions[name])
            if error:
                return HTTPStatus.CONFLICT, {"error": error, "timestamp": utc_now()}
            return HTTPStatus.OK, {"ok": True, "detail": value.get("detail", "仿真命令已接受"), "timestamp": utc_now()}
        if name in {"arm", "takeoff", "hover", "rtl", "land"}:
            ok, detail = self.gcs.run(name)
            return (HTTPStatus.OK if ok else HTTPStatus.CONFLICT), {"ok": ok, "detail": detail, "timestamp": utc_now()}
        return HTTPStatus.NOT_FOUND, {"error": "接口不存在", "timestamp": utc_now()}


class ApiHandler(BaseHTTPRequestHandler):
    service: Service

    def log_message(self, format: str, *args: object) -> None:
        """容器日志不记录请求体。"""

    def send_json(self, status: HTTPStatus, payload: dict[str, Any]) -> None:
        raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def request_body(self) -> tuple[dict[str, Any] | None, str | None]:
        """Read a bounded JSON action object without exposing arbitrary file or shell inputs."""
        content_length = self.headers.get("Content-Length", "0")
        try:
            length = int(content_length)
        except ValueError:
            return None, "Content-Length 非法"
        if length < 0 or length > MAX_ACTION_BODY_BYTES:
            return None, f"请求体不能超过 {MAX_ACTION_BODY_BYTES} 字节"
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
        parsed = urlparse(self.path)
        if parsed.path == "/healthz":
            self.send_json(HTTPStatus.OK, {"ok": True, "timestamp": utc_now()})
        elif parsed.path == "/api/v1/status":
            self.send_json(HTTPStatus.OK, self.service.build_status())
        elif parsed.path == "/api/v1/logs/plane":
            query = parse_qs(parsed.query)
            try:
                cursor = int(query.get("cursor", ["0"])[0])
                limit = int(query.get("limit", [str(MAX_LOG_CHUNK_BYTES)])[0])
            except ValueError:
                self.send_json(HTTPStatus.BAD_REQUEST, {"error": "cursor 和 limit 必须为整数"})
                return
            self.send_json(HTTPStatus.OK, self.service.plane_log(cursor, limit))
        else:
            self.send_json(HTTPStatus.NOT_FOUND, {"error": "接口不存在"})

    def do_POST(self) -> None:  # noqa: N802
        prefix = "/api/v1/actions/"
        if self.path.startswith(prefix):
            request_body, error = self.request_body()
            if error:
                self.send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": error, "timestamp": utc_now()})
                return
            assert request_body is not None
            status, payload = self.service.action(self.path.removeprefix(prefix), request_body)
            self.send_json(status, payload)
        else:
            self.send_json(HTTPStatus.NOT_FOUND, {"error": "接口不存在"})


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="单机中制导试验台控制 API")
    parser.add_argument("--bind", default=os.environ.get("MIDCOURSE_API_BIND", "127.0.0.1"))
    parser.add_argument("--port", type=int, default=int(os.environ.get("MIDCOURSE_API_PORT", "8081")))
    parser.add_argument("--runtime-dir", type=Path, default=Path(os.environ.get("MIDCOURSE_RUNTIME_DIR", "/run/midcourse-lab")))
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    gcs = GcsClient(Path(os.environ.get("MIDCOURSE_GCS_SIM", "/opt/radar-bridge/gcs_sim")),
                    Path(os.environ.get("MIDCOURSE_GCS_LIBRARY_DIR", "/opt/radar-bridge/lib")),
                    os.environ.get("MIDCOURSE_ZENOH_ENDPOINT", "tcp/127.0.0.1:7447"),
                    os.environ.get("MIDCOURSE_PLANE_ID", "uav1"), os.environ.get("MIDCOURSE_STATION_ID", "LAB"))
    service = Service(args.runtime_dir, os.environ.get("MIDCOURSE_SIMULATOR_URL", "http://127.0.0.1:8082"), gcs)
    ApiHandler.service = service
    server = ThreadingHTTPServer((args.bind, args.port), ApiHandler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
