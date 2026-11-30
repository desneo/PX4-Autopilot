#!/usr/bin/env python3
"""一键重编译、测试并将当前 midcourse_alg/onboard 集成到 plane-uav1。"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
from typing import Any
import urllib.error
import urllib.request


ROOT = Path(__file__).resolve().parents[1]
ACTIVE_TASK_STATES = frozenset({"preparing", "running"})


class ReintegrateError(RuntimeError):
    """任务无法安全停止，或构建/替换流程失败。"""


def api_request(api_url: str, path: str, *, method: str = "GET", timeout: float = 3.0) -> dict[str, Any]:
    body = b"{}" if method == "POST" else None
    request = urllib.request.Request(
        f"{api_url.rstrip('/')}{path}",
        data=body,
        method=method,
        headers={"Content-Type": "application/json"},
    )
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(request, timeout=timeout) as response:
        payload = response.read()
    if not payload:
        return {}
    try:
        value = json.loads(payload.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ReintegrateError(f"控制 API 返回的不是合法 JSON: {error}") from error
    if not isinstance(value, dict):
        raise ReintegrateError("控制 API 返回值必须是 JSON object")
    return value


def task_state(api_url: str) -> str:
    status = api_request(api_url, "/api/v1/status")
    task = status.get("task")
    state = task.get("state") if isinstance(task, dict) else None
    if not isinstance(state, str) or not state:
        raise ReintegrateError("控制 API 状态缺少 task.state")
    return state


def stop_active_task(api_url: str, timeout: int) -> None:
    try:
        state = task_state(api_url)
    except (OSError, urllib.error.URLError) as error:
        print(f"[plane-dev] 控制 API 当前不可用，按试验台未启动处理: {error}", flush=True)
        return
    if state not in ACTIVE_TASK_STATES:
        print(f"[plane-dev] 当前任务状态={state}，无需停止任务", flush=True)
        return

    print(f"[plane-dev] 当前任务状态={state}，先请求停止任务", flush=True)
    try:
        api_request(api_url, "/api/v1/actions/stop_task", method="POST", timeout=5.0)
    except (OSError, urllib.error.URLError) as error:
        raise ReintegrateError(f"停止任务请求失败: {error}") from error

    deadline = time.monotonic() + timeout
    while True:
        try:
            state = task_state(api_url)
        except (OSError, urllib.error.URLError, ReintegrateError) as error:
            raise ReintegrateError(f"等待任务停止时无法读取控制 API 状态: {error}") from error
        if state not in ACTIVE_TASK_STATES:
            print(f"[plane-dev] 任务已退出活动状态，当前状态={state}", flush=True)
            return
        remaining = max(0, int(deadline - time.monotonic()))
        if remaining <= 0:
            raise ReintegrateError(f"等待任务停止超时，当前状态={state}")
        print(f"[plane-dev] 等待任务停止：状态={state}，剩余最多 {remaining} 秒", flush=True)
        time.sleep(1)


def run(command: list[str]) -> None:
    print("[plane-dev] 执行:", " ".join(command), flush=True)
    result = subprocess.run(command, cwd=ROOT, check=False)
    if result.returncode != 0:
        raise ReintegrateError(f"命令失败，退出码 {result.returncode}: {' '.join(command)}")


def reintegrate(args: argparse.Namespace) -> None:
    build = [sys.executable, str(ROOT / "scripts" / "build_dev_plane.py"), "--jobs", str(args.jobs)]
    if args.tag:
        build.extend(["--tag", args.tag])
    if args.dry_run:
        build.append("--dry-run")
        run(build)
        print("[plane-dev] 演练: 构建通过后将执行 labctl.py up，仅替换镜像引用变化的 plane-uav1")
        print("[plane-dev] 演练: 随后将执行 labctl.py status；不会调用 down，也不会重建其他五个镜像")
        return

    print("[plane-dev] 阶段 1/3：确认没有活动的中制导任务", flush=True)
    stop_active_task(args.api_url, args.stop_timeout)
    print("[plane-dev] 阶段 2/3：重编译 midcourse_alg 与 onboard，运行镜像内 CTest", flush=True)
    run(build)
    print("[plane-dev] 阶段 3/3：应用新 plane 镜像并检查容器状态", flush=True)
    run([sys.executable, str(ROOT / "scripts" / "labctl.py"), "up"])
    run([sys.executable, str(ROOT / "scripts" / "labctl.py"), "status"])
    print("[plane-dev] 完成: 新 plane 已集成；PX4/Gazebo 与其他五个服务未参与本次镜像构建")


def positive_integer(value: str) -> int:
    try:
        number = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("必须是正整数") from error
    if number < 1:
        raise argparse.ArgumentTypeError("必须大于或等于 1")
    return number


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tag", help="传给 build_dev_plane.py 的唯一 dev-* 镜像 tag")
    parser.add_argument("--jobs", type=positive_integer, default=2, help="镜像内编译并行数，默认 2")
    parser.add_argument("--api-url", default="http://127.0.0.1:8081", help="控制 API 地址")
    parser.add_argument("--stop-timeout", type=positive_integer, default=20, help="活动任务停止超时秒数")
    parser.add_argument("--dry-run", action="store_true", help="校验构建输入并显示计划，不构建或替换容器")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    try:
        reintegrate(args)
    except ReintegrateError as error:
        print(f"错误: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
