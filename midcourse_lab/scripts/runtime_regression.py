#!/usr/bin/env python3
"""运行中的中制导试验台验收检查器。

默认只读取控制 API 的状态；只有传入 --start-midcourse 才会下发一键启动命令。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.request import ProxyHandler, Request, build_opener


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_RESULTS_DIR = ROOT / "runtime" / "results"
REQUIRED_COMPONENTS = ("runtime", "simulator", "zenoh", "radar", "plane")
READY_COMPONENTS = ("runtime", "simulator", "zenoh", "radar")
REQUIRED_ACTIONS = (
    "start_midcourse",
    "stop_task",
    "aircraft_command",
    "reset_scenario",
    "spawn_target",
    "reset_target",
    "radar_start",
    "radar_stop",
    "configure_radar",
)
TASK_STATES = {"idle", "preparing", "running", "failed", "stopped"}
PHASES = TASK_STATES | {"ready", "configuration_error", "unknown"}


class ApiRequestError(RuntimeError):
    """控制 API 无法完成请求或返回了不可用响应。"""


@dataclass
class ValidationResult:
    """状态契约及就绪条件的判定结果。"""

    checks: list[dict[str, Any]] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)

    @property
    def schema_ok(self) -> bool:
        return not self.errors

    @property
    def ready(self) -> bool:
        return self.schema_ok and all(
            check["passed"] for check in self.checks if check["category"] == "readiness"
        )

    def add(self, name: str, passed: bool, detail: str, category: str = "schema") -> None:
        self.checks.append({"name": name, "category": category, "passed": passed, "detail": detail})
        if category == "schema" and not passed:
            self.errors.append(detail)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def require_mapping(result: ValidationResult, value: Any, name: str) -> dict[str, Any]:
    passed = isinstance(value, dict)
    result.add(name, passed, f"{name} 必须是对象" if not passed else f"{name} 类型正确")
    return value if passed else {}


def require_string(result: ValidationResult, value: Any, name: str, *, allow_empty: bool = False) -> str:
    passed = isinstance(value, str) and (allow_empty or bool(value.strip()))
    result.add(name, passed, f"{name} 必须是非空字符串" if not passed else f"{name} 类型正确")
    return value if passed else ""


def require_bool(result: ValidationResult, value: Any, name: str) -> bool:
    passed = isinstance(value, bool)
    result.add(name, passed, f"{name} 必须是布尔值" if not passed else f"{name} 类型正确")
    return value if passed else False


def require_nonnegative_int(result: ValidationResult, value: Any, name: str) -> int:
    passed = is_int(value) and value >= 0
    result.add(name, passed, f"{name} 必须是非负整数" if not passed else f"{name} 类型正确")
    return value if passed else 0


class ControlApiClient:
    """仅使用 Python 标准库直连控制 API，不接受宿主机代理设置。"""

    def __init__(self, base_url: str, timeout_seconds: float):
        self.base_url = base_url.rstrip("/")
        self.timeout_seconds = timeout_seconds
        # 控制 API 常绑定在 127.0.0.1。开发机设置 HTTP(S)_PROXY 而未设置
        # NO_PROXY 时，标准 urlopen 会把本机请求交给代理，导致验收读到代理的 502。
        self.opener = build_opener(ProxyHandler({}))

    def request(self, path: str, method: str = "GET") -> tuple[int, dict[str, Any]]:
        request = Request(
            f"{self.base_url}{path}",
            data=b"{}" if method == "POST" else None,
            method=method,
            headers={"Content-Type": "application/json"} if method == "POST" else {},
        )
        try:
            with self.opener.open(request, timeout=self.timeout_seconds) as response:
                status = response.status
                raw = response.read()
        except HTTPError as error:
            status = error.code
            raw = error.read()
        except (URLError, TimeoutError, OSError) as error:
            raise ApiRequestError(f"控制 API 请求失败: {error}") from error
        try:
            value = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as error:
            raise ApiRequestError(f"控制 API 返回的不是合法 JSON: {error}") from error
        if not isinstance(value, dict):
            raise ApiRequestError("控制 API 返回的 JSON 根节点必须是对象")
        return status, value

    def status(self) -> dict[str, Any]:
        status, value = self.request("/api/v1/status")
        if status != 200:
            raise ApiRequestError(f"读取 /api/v1/status 失败，HTTP {status}: {value.get('error', '未知错误')}")
        return value

    def start_midcourse(self) -> dict[str, Any]:
        status, value = self.request("/api/v1/actions/start_midcourse", method="POST")
        if status != 202 or value.get("ok") is not True:
            detail = value.get("detail") or value.get("error") or "未知错误"
            raise ApiRequestError(f"启动中制导任务失败，HTTP {status}: {detail}")
        return value


def validate_status(status: Any) -> ValidationResult:
    """校验控制 API 的公开状态契约，并从中推导是否可启动任务。"""
    result = ValidationResult()
    root = require_mapping(result, status, "status")
    timestamp = require_string(result, root.get("timestamp"), "status.timestamp")
    phase = require_string(result, root.get("phase"), "status.phase")
    result.add(
        "status.phase.value",
        phase in PHASES,
        f"status.phase 不支持: {phase!r}" if phase not in PHASES else "status.phase 取值受支持",
    )
    if timestamp:
        # 只要求字符串格式由服务端统一生成，不在此限制具体时区表示法。
        result.add("status.timestamp.value", "T" in timestamp, "status.timestamp 必须为 ISO-8601 时间字符串" if "T" not in timestamp else "status.timestamp 格式可识别")

    components = require_mapping(result, root.get("components"), "status.components")
    component_values: dict[str, bool] = {}
    for component_name in REQUIRED_COMPONENTS:
        component = require_mapping(result, components.get(component_name), f"status.components.{component_name}")
        component_values[component_name] = require_bool(
            result, component.get("ready"), f"status.components.{component_name}.ready"
        )
        require_string(result, component.get("detail"), f"status.components.{component_name}.detail")
    for component_name in READY_COMPONENTS:
        ready = component_values[component_name]
        result.add(
            f"ready.{component_name}",
            ready,
            f"{component_name} 已就绪" if ready else f"{component_name} 尚未就绪",
            category="readiness",
        )
    if not component_values["plane"]:
        result.warnings.append("plane 尚未上报新鲜 VehicleState；start_midcourse 会在任务准备阶段确认机载连接")

    actions = require_mapping(result, root.get("actions"), "status.actions")
    action_values: dict[str, bool] = {}
    for action_name in REQUIRED_ACTIONS:
        action_values[action_name] = require_bool(result, actions.get(action_name), f"status.actions.{action_name}")
    result.add(
        "ready.start_midcourse",
        action_values["start_midcourse"],
        "可接受一键中制导命令" if action_values["start_midcourse"] else "控制 API 当前拒绝一键中制导命令",
        category="readiness",
    )

    task = require_mapping(result, root.get("task"), "status.task")
    task_state = require_string(result, task.get("state"), "status.task.state")
    result.add(
        "status.task.state.value",
        task_state in TASK_STATES,
        f"status.task.state 不支持: {task_state!r}" if task_state not in TASK_STATES else "status.task.state 取值受支持",
    )
    result.add(
        "ready.task_not_failed",
        task_state != "failed",
        "当前任务未处于失败状态" if task_state != "failed" else "当前任务已失败，请先排查日志并恢复试验台",
        category="readiness",
    )
    require_string(result, task.get("detail"), "status.task.detail")
    required_frames = task.get("required_history_frames")
    result.add(
        "status.task.required_history_frames",
        is_int(required_frames) and required_frames > 0,
        "status.task.required_history_frames 必须为正整数"
        if not (is_int(required_frames) and required_frames > 0)
        else "status.task.required_history_frames 类型正确",
    )
    received_frames = require_nonnegative_int(result, task.get("received_history_frames"), "status.task.received_history_frames")
    if is_int(required_frames) and required_frames > 0:
        result.add(
            "status.task.history_bounds",
            received_frames <= required_frames or task_state in {"preparing", "running", "failed"},
            "status.task.received_history_frames 合理" if received_frames <= required_frames or task_state in {"preparing", "running", "failed"}
            else "非准备任务的雷达历史帧数不能超过要求帧数",
        )
    track_id = task.get("track_id")
    result.add(
        "status.task.track_id",
        track_id is None or isinstance(track_id, str),
        "status.task.track_id 必须为字符串或 null" if not (track_id is None or isinstance(track_id, str)) else "status.task.track_id 类型正确",
    )

    radar = require_mapping(result, root.get("radar"), "status.radar")
    scan_hz = radar.get("scan_hz")
    result.add(
        "status.radar.scan_hz",
        scan_hz is None or is_number(scan_hz),
        "status.radar.scan_hz 必须为数字或 null" if not (scan_hz is None or is_number(scan_hz)) else "status.radar.scan_hz 类型正确",
    )
    require_nonnegative_int(result, radar.get("valid_scans"), "status.radar.valid_scans")

    aircraft = root.get("aircraft")
    result.add(
        "status.aircraft",
        isinstance(aircraft, list) and bool(aircraft),
        "status.aircraft 必须是至少含一架飞机的列表" if not (isinstance(aircraft, list) and bool(aircraft)) else "status.aircraft 类型正确",
    )
    if isinstance(aircraft, list):
        for index, item in enumerate(aircraft):
            item_mapping = require_mapping(result, item, f"status.aircraft[{index}]")
            require_string(result, item_mapping.get("plane_id"), f"status.aircraft[{index}].plane_id")
            require_string(result, item_mapping.get("mavlink"), f"status.aircraft[{index}].mavlink")
            require_string(result, item_mapping.get("state"), f"status.aircraft[{index}].state")
            result.add(
                f"status.aircraft[{index}].position",
                "position" in item_mapping,
                f"status.aircraft[{index}].position 字段缺失" if "position" not in item_mapping else f"status.aircraft[{index}].position 字段存在",
            )

    targets = root.get("targets")
    result.add(
        "status.targets",
        isinstance(targets, list),
        "status.targets 必须是列表" if not isinstance(targets, list) else "status.targets 类型正确",
    )
    if isinstance(targets, list):
        for index, item in enumerate(targets):
            item_mapping = require_mapping(result, item, f"status.targets[{index}]")
            require_string(result, item_mapping.get("track_id"), f"status.targets[{index}].track_id")
            require_nonnegative_int(result, item_mapping.get("history_frames"), f"status.targets[{index}].history_frames")
            result.add(
                f"status.targets[{index}].position",
                "position" in item_mapping,
                f"status.targets[{index}].position 字段缺失" if "position" not in item_mapping else f"status.targets[{index}].position 字段存在",
            )
    return result


def default_output_path() -> Path:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    return DEFAULT_RESULTS_DIR / f"acceptance-{stamp}.json"


def write_report(path: Path, report: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)


def append_validation(report: dict[str, Any], validation: ValidationResult) -> None:
    report["checks"] = validation.checks
    report["schema_ok"] = validation.schema_ok
    report["ready"] = validation.ready
    report["errors"] = validation.errors
    report["warnings"] = validation.warnings


def build_report(api_url: str, start_midcourse: bool, started_at: str) -> dict[str, Any]:
    return {
        "schema_version": 1,
        "started_at": started_at,
        "completed_at": None,
        "api_url": api_url,
        "start_midcourse_requested": start_midcourse,
        "start_midcourse_triggered": False,
        "outcome": "failed",
        "schema_ok": False,
        "ready": False,
        "checks": [],
        "errors": [],
        "warnings": [],
        "events": [],
    }


def collect_status(client: ControlApiClient, report: dict[str, Any], event: str) -> tuple[dict[str, Any], ValidationResult]:
    status = client.status()
    validation = validate_status(status)
    report["status"] = status
    report["events"].append({"at": utc_now(), "event": event, "task_state": status.get("task", {}).get("state")})
    append_validation(report, validation)
    return status, validation


def execute(args: argparse.Namespace) -> tuple[int, dict[str, Any], Path]:
    """执行一次验收；返回进程退出码、报告内容和落盘路径。"""
    output = args.output or default_output_path()
    started_at = utc_now()
    report = build_report(args.api_url, args.start_midcourse, started_at)
    client = ControlApiClient(args.api_url, args.http_timeout)
    exit_code = 1
    try:
        status, validation = collect_status(client, report, "read_status")
        if not validation.schema_ok:
            report["errors"].append("控制 API 状态契约校验失败")
        elif not validation.ready:
            report["errors"].append("试验台尚未就绪，未执行任何控制动作")
        elif not args.start_midcourse:
            report["outcome"] = "passed"
            exit_code = 0
        else:
            current_state = status["task"]["state"]
            if current_state == "running":
                report["events"].append({"at": utc_now(), "event": "already_running"})
            elif current_state == "preparing":
                report["events"].append({"at": utc_now(), "event": "wait_existing_preparation"})
            else:
                response = client.start_midcourse()
                report["start_midcourse_triggered"] = True
                report["events"].append({"at": utc_now(), "event": "start_midcourse", "response": response})
            deadline = time.monotonic() + args.timeout
            while True:
                status, validation = collect_status(client, report, "poll_status")
                current_state = status.get("task", {}).get("state")
                if not validation.schema_ok:
                    report["errors"].append("轮询期间控制 API 状态契约校验失败")
                    break
                if current_state == "running":
                    report["outcome"] = "passed"
                    exit_code = 0
                    break
                if current_state == "failed":
                    detail = status.get("task", {}).get("detail", "未提供失败原因")
                    report["errors"].append(f"中制导任务失败: {detail}")
                    break
                if time.monotonic() >= deadline:
                    report["errors"].append(f"等待中制导任务进入 running 状态超时（{args.timeout:g} 秒）")
                    break
                time.sleep(args.poll_interval)
    except ApiRequestError as error:
        report["errors"].append(str(error))
    finally:
        report["completed_at"] = utc_now()
        write_report(output, report)
    return exit_code, report, output


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="校验运行中的中制导试验台控制 API；默认不发送任何控制命令")
    parser.add_argument("--api-url", default="http://127.0.0.1:8081", help="控制 API 地址，默认 %(default)s")
    parser.add_argument("--start-midcourse", action="store_true", help="显式允许发送一键启动中制导命令，并等待任务运行结果")
    parser.add_argument("--timeout", type=float, default=180.0, help="启用 --start-midcourse 时的总等待秒数，默认 %(default)g")
    parser.add_argument("--poll-interval", type=float, default=1.0, help="启用 --start-midcourse 时的轮询间隔秒数，默认 %(default)g")
    parser.add_argument("--http-timeout", type=float, default=5.0, help="单次 HTTP 请求超时秒数，默认 %(default)g")
    parser.add_argument("--output", type=Path, help="JSON 报告文件路径；默认写入 runtime/results/")
    args = parser.parse_args(argv)
    if not args.api_url.startswith(("http://", "https://")):
        parser.error("--api-url 必须以 http:// 或 https:// 开头")
    for option in ("timeout", "poll_interval", "http_timeout"):
        if getattr(args, option) <= 0:
            parser.error(f"--{option.replace('_', '-')} 必须大于 0")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    exit_code, report, output = execute(args)
    outcome = "通过" if exit_code == 0 else "失败"
    print(f"运行态验收{outcome}，报告已写入: {output}")
    for error in report["errors"]:
        print(f"错误: {error}", file=sys.stderr)
    for check in report["checks"]:
        if check.get("category") == "readiness" and not check.get("passed"):
            print(f"未就绪: {check.get('detail', '未提供原因')}", file=sys.stderr)
    for warning in report["warnings"]:
        print(f"提示: {warning}", file=sys.stderr)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
