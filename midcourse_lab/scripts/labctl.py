#!/usr/bin/env python3
"""单机中制导试验台的配置生成与宿主机预检工具。"""

from __future__ import annotations

import argparse
import configparser
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
from typing import Any

try:
    import tomllib
except ModuleNotFoundError:  # Ubuntu 22.04 的 Python 3.10 不自带 tomllib。
    tomllib = None


ROOT = Path(__file__).resolve().parents[1]
CONFIG_DIR = ROOT / "config"
RUNTIME_DIR = ROOT / "runtime"
COMPOSE_FILE = ROOT / "compose" / "compose.yaml"
WSL_COMPOSE_FILE = ROOT / "compose" / "compose.wsl.yaml"
EXAMPLE_CONFIG = CONFIG_DIR / "lab.example.toml"
DEFAULT_CONFIG = CONFIG_DIR / "lab.toml"
IMAGES_CONFIG = CONFIG_DIR / "images.ini"

# 场景 02 的 PX4 onboard MAVLink 实例在 14280 接收，并固定向 14030 发送。
# simulator 与 plane 使用 host network 时，plane 必须监听 14030；若连接 14280，
# MAVSDK 会与 PX4 竞争同一个本地 UDP 端口，重启后的收包结果取决于 socket 绑定顺序。
PX4_MAVLINK_LOCAL_BASE_PORT = 14280
PLANE_MAVLINK_LISTEN_BASE_PORT = 14030

IMAGE_KEYS = {
    "ZENOH_ROUTER_IMAGE": "zenoh_router",
    "SIMULATOR_IMAGE": "simulator",
    "RADAR_BRIDGE_IMAGE": "radar_bridge",
    "PLANE_IMAGE": "plane",
    "CONTROL_API_IMAGE": "control_api",
    "CONSOLE_WEB_IMAGE": "console_web",
}

COMPOSE_PROJECT_NAME = "midcourse-lab"
COLD_START_STATE_FILES = ("mission.json", "radar-bridge.json")


class LabError(RuntimeError):
    """可直接展示给部署人员的配置或环境错误。"""


def read_config(path: Path) -> dict[str, Any]:
    if not path.is_file():
        raise LabError(f"配置文件不存在: {path}；请先执行 init")
    try:
        raw_text = path.read_text(encoding="utf-8")
        config = tomllib.loads(raw_text) if tomllib is not None else parse_simple_toml(raw_text)
    except ValueError as exc:
        raise LabError(f"配置文件 TOML 格式错误: {exc}") from exc
    if not isinstance(config, dict):
        raise LabError("配置文件根节点必须是对象")
    return config


def parse_simple_toml(raw_text: str) -> dict[str, Any]:
    """兼容本工程部署文件使用的 TOML 子集，供 Ubuntu 22.04 开发机预检。"""
    result: dict[str, dict[str, Any]] = {}
    current: dict[str, Any] | None = None
    for line_number, original_line in enumerate(raw_text.splitlines(), start=1):
        line = original_line.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("[") and line.endswith("]"):
            section_name = line[1:-1].strip()
            if not section_name or "." in section_name:
                raise ValueError(f"第 {line_number} 行的 section 非法")
            current = result.setdefault(section_name, {})
            continue
        if current is None or "=" not in line:
            raise ValueError(f"第 {line_number} 行必须位于 section 内且包含 =")
        key, raw_value = (item.strip() for item in line.split("=", 1))
        if not key:
            raise ValueError(f"第 {line_number} 行缺少配置键")
        if raw_value in {"true", "false"}:
            value: Any = raw_value == "true"
        elif raw_value.startswith('"') and raw_value.endswith('"'):
            try:
                value = json.loads(raw_value)
            except json.JSONDecodeError as exc:
                raise ValueError(f"第 {line_number} 行字符串非法") from exc
        else:
            try:
                value = int(raw_value)
            except ValueError as exc:
                raise ValueError(f"第 {line_number} 行仅支持字符串、整数和布尔值") from exc
        current[key] = value
    return result


def section(config: dict[str, Any], name: str) -> dict[str, Any]:
    value = config.get(name)
    if not isinstance(value, dict):
        raise LabError(f"配置缺少 [{name}] section")
    return value


def require_string(values: dict[str, Any], key: str) -> str:
    value = values.get(key)
    if not isinstance(value, str) or not value.strip():
        raise LabError(f"配置项 {key} 必须是非空字符串")
    return value.strip()


def require_int(values: dict[str, Any], key: str, lower: int, upper: int) -> int:
    value = values.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or not lower <= value <= upper:
        raise LabError(f"配置项 {key} 必须在 {lower} 到 {upper} 之间")
    return value


def require_bool(values: dict[str, Any], key: str) -> bool:
    value = values.get(key)
    if not isinstance(value, bool):
        raise LabError(f"配置项 {key} 必须是 true 或 false")
    return value


def optional_int(values: dict[str, Any], key: str, default: int, lower: int, upper: int) -> int:
    """兼容发布包升级时新增、且可安全采用默认值的端口配置。"""
    if key not in values:
        return default
    return require_int(values, key, lower, upper)


def read_image_references(path: Path = IMAGES_CONFIG) -> dict[str, str]:
    """读取发布镜像引用，禁止 render 将其退回占位值。"""
    if not path.is_file():
        raise LabError(f"镜像配置不存在: {path}")
    parser = configparser.ConfigParser(interpolation=None)
    try:
        parser.read(path, encoding="utf-8")
    except configparser.Error as exc:
        raise LabError(f"镜像配置 INI 格式错误: {exc}") from exc
    if not parser.has_section("images"):
        raise LabError("镜像配置缺少 [images] section")
    images: dict[str, str] = {}
    for environment_key, config_key in IMAGE_KEYS.items():
        value = parser.get("images", config_key, fallback="").strip()
        if not value or any(character.isspace() for character in value):
            raise LabError(f"镜像配置项 images.{config_key} 必须是无空白的镜像引用")
        images[environment_key] = value
    return images


def validate_config(config: dict[str, Any]) -> dict[str, Any]:
    target = section(config, "target")
    simulator = section(config, "simulator")
    radar = section(config, "radar")
    zenoh = section(config, "zenoh")

    web_bind = require_string(target, "web_bind")
    if web_bind not in {"127.0.0.1", "0.0.0.0"}:
        raise LabError("target.web_bind 仅支持 127.0.0.1 或 0.0.0.0")
    radar_bind = require_string(radar, "udp_bind")
    if radar_bind != "127.0.0.1":
        raise LabError("radar.udp_bind 必须为 127.0.0.1，仿真雷达不可对外暴露")

    rendered = {
        "host_name": require_string(target, "host_name"),
        "install_dir": require_string(target, "install_dir"),
        "web_bind": web_bind,
        "web_port": require_int(target, "web_port", 1024, 65535),
        "api_port": require_int(target, "api_port", 1024, 65535),
        "scenario": require_string(simulator, "scenario"),
        "aircraft_count": require_int(simulator, "aircraft_count", 1, 1),
        "mavlink_base_port": require_int(
            simulator,
            "mavlink_udp_base_port",
            PX4_MAVLINK_LOCAL_BASE_PORT,
            PX4_MAVLINK_LOCAL_BASE_PORT,
        ),
        "plane_mavlink_base_port": PLANE_MAVLINK_LISTEN_BASE_PORT,
        "simulator_control_port": optional_int(simulator, "control_port", 8082, 1024, 65535),
        "headless": require_bool(simulator, "headless"),
        "radar_bind": radar_bind,
        "radar_port": require_int(radar, "udp_port", 1024, 65535),
        "radar_scan_hz": require_int(radar, "scan_hz", 1, 2),
        "required_history_frames": require_int(radar, "required_history_frames", 20, 200),
        "zenoh_port": require_int(zenoh, "listen_port", 1024, 65535),
    }
    ports = [
        rendered["web_port"],
        rendered["api_port"],
        rendered["simulator_control_port"],
        rendered["radar_port"],
        rendered["zenoh_port"],
    ]
    ports.extend(rendered["mavlink_base_port"] + index for index in range(rendered["aircraft_count"]))
    ports.extend(rendered["plane_mavlink_base_port"] + index for index in range(rendered["aircraft_count"]))
    if len(ports) != len(set(ports)):
        raise LabError("Web、API、雷达、Zenoh 与 MAVLink 端口必须互不重复")
    return rendered


def render_env(values: dict[str, Any], image_values: dict[str, str] | None = None) -> str:
    if image_values is None:
        image_values = read_image_references()
    result = {
        **image_values,
        "WEB_BIND": values["web_bind"],
        "WEB_PORT": str(values["web_port"]),
        "API_PORT": str(values["api_port"]),
        "SIMULATOR_SCENARIO": values["scenario"],
        "SIMULATOR_AIRCRAFT_COUNT": str(values["aircraft_count"]),
        "SIMULATOR_MAVLINK_BASE_PORT": str(values["mavlink_base_port"]),
        "SIMULATOR_CONTROL_PORT": str(values["simulator_control_port"]),
        "SIMULATOR_HEADLESS": "true" if values["headless"] else "false",
        "RADAR_UDP_BIND": values["radar_bind"],
        "RADAR_UDP_PORT": str(values["radar_port"]),
        "RADAR_SCAN_HZ": str(values["radar_scan_hz"]),
        "ZENOH_ENDPOINT": f"tcp/127.0.0.1:{values['zenoh_port']}",
        "UAV1_MAVLINK_URL": f"udpin://127.0.0.1:{values['plane_mavlink_base_port']}",
        # control-api 要在宿主机 bind mount 的 runtime/ 内原子写入任务状态。
        # 使用调用 labctl 的 UID/GID，避免镜像内固定 UID 与宿主机目录所有者不一致。
        "CONTROL_API_UID": str(os.getuid()),
        "CONTROL_API_GID": str(os.getgid()),
    }
    return "".join(f"{key}={value}\n" for key, value in result.items())


def render_zenoh_config(values: dict[str, Any]) -> str:
    return json.dumps(
        {
            "mode": "router",
            "listen": {"endpoints": [f"tcp/127.0.0.1:{values['zenoh_port']}"]},
            "scouting": {"multicast": {"enabled": False}, "gossip": {"enabled": False}},
        },
        ensure_ascii=False,
        indent=2,
    ) + "\n"


def render_plane_config(values: dict[str, Any]) -> str:
    return "\n".join(
        [
            "[system]",
            "safe_height_m = 30.0",
            "board_ip = 127.0.0.1",
            "log_dir = logs",
            "state_report_period_ms = 100",
            "",
            "[communication]",
            "plane_id = uav1",
            "station_id = LAB",
            "zenoh_config_file =",
            f"zenoh_connect = tcp/127.0.0.1:{values['zenoh_port']}",
            "zenoh_listen =",
            "debug_log = false",
            "ack_timeout_ms = 500",
            "ack_max_retries = 3",
            "rx_queue_max = 1024",
            "gcs_link_timeout_ms = 2000",
            "",
            "[camera]",
            "pod_video_url =",
            "",
            "[flight_control]",
            "link_type = udp",
            f"udp_url = udpin://127.0.0.1:{values['plane_mavlink_base_port']}",
            "serial_device =",
            "serial_baud = 57600",
            "heartbeat_timeout_ms = 5000",
            "route_speed_m_s = 5.0",
            "",
            "[behavior_tree]",
            "tick_interval_ms = 50",
            "node_timeout_ms = 30000",
            "takeoff_tolerance_m = 1.0",
            "height_adjust_timeout_ms = 120000",
            "height_adjust_tolerance_m = 1.0",
            "",
            "[safety]",
            "alert_voltage_threshold_v = 21.0",
            "",
            "[midcourse]",
            f"init_timeout_ms = {max(30000, values['required_history_frames'] * 1000)}",
            "target_invalid_grace_s = 3.0",
            "r_min_m = 50.0",
            "",
        ]
    )


def render_topology(values: dict[str, Any]) -> dict[str, Any]:
    return {
        "target": {"host_name": values["host_name"], "install_dir": values["install_dir"]},
        "services": {
            "console": f"http://{values['web_bind']}:{values['web_port']}",
            "control_api": f"http://127.0.0.1:{values['api_port']}",
            "simulator_control": f"http://127.0.0.1:{values['simulator_control_port']}",
            "zenoh": f"tcp/127.0.0.1:{values['zenoh_port']}",
            "radar_udp": f"127.0.0.1:{values['radar_port']}",
        },
        "aircraft": [
            {
                "plane_id": f"uav{index + 1}",
                "mavlink": f"udpin://127.0.0.1:{values['plane_mavlink_base_port'] + index}",
            }
            for index in range(values["aircraft_count"])
        ],
        "required_history_frames": values["required_history_frames"],
    }


def command_init(config_path: Path) -> int:
    if config_path.exists():
        print(f"保留已有配置: {config_path}")
    else:
        host_name = platform.node() or "midcourse-host"
        example_text = EXAMPLE_CONFIG.read_text(encoding="utf-8")
        config_path.write_text(
            example_text.replace('host_name = "midcourse-host"', f"host_name = {json.dumps(host_name)}"),
            encoding="utf-8",
        )
        print(f"已创建配置: {config_path}")
    print("请检查 target.web_bind 后执行: python3 scripts/labctl.py render")
    return 0


def command_render(config_path: Path) -> int:
    values = validate_config(read_config(config_path))
    image_values = read_image_references()
    RUNTIME_DIR.mkdir(parents=True, exist_ok=True)
    # 受控算法安装器将可选的热替换库写入该目录；render 不删除已有产物。
    (RUNTIME_DIR / "algorithm").mkdir(parents=True, exist_ok=True)
    (RUNTIME_DIR / ".env").write_text(render_env(values, image_values), encoding="utf-8")
    (RUNTIME_DIR / "zenoh-router.json5").write_text(render_zenoh_config(values), encoding="utf-8")
    (RUNTIME_DIR / "plane-uav1.conf").write_text(render_plane_config(values), encoding="utf-8")
    topology = render_topology(values)
    (RUNTIME_DIR / "topology.json").write_text(
        json.dumps(topology, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(f"已生成运行时配置: {RUNTIME_DIR}")
    print(f"浏览器入口: {topology['services']['console']}")
    return 0


def os_release() -> dict[str, str]:
    release_path = Path("/etc/os-release")
    if not release_path.is_file():
        return {}
    values: dict[str, str] = {}
    for line in release_path.read_text(encoding="utf-8").splitlines():
        if "=" in line:
            key, value = line.split("=", 1)
            values[key] = value.strip().strip('"')
    return values


def running_in_wsl() -> bool:
    """只在 WSL2 中叠加 D3D12 图形运行时配置。"""
    markers = [platform.release().lower()]
    try:
        markers.append(Path("/proc/version").read_text(encoding="utf-8").lower())
    except OSError:
        pass
    return any("microsoft" in marker or "wsl" in marker for marker in markers)


def wsl_graphics_ready() -> bool:
    """Gazebo 无头相机仍要通过 WSL vGPU 建立 EGL 渲染上下文。"""
    return Path("/dev/dxg").exists() and Path("/usr/lib/wsl/lib").is_dir()


def command_doctor() -> int:
    failures: list[str] = []
    warnings: list[str] = []
    machine = platform.machine().lower()
    if machine not in {"x86_64", "amd64"}:
        failures.append(f"CPU 架构必须是 x86_64，当前为 {machine}")
    release = os_release()
    if release.get("ID") != "ubuntu" or release.get("VERSION_ID") != "24.04":
        failures.append(
            f"首版仅支持 Ubuntu 24.04，当前为 {release.get('PRETTY_NAME', '未知系统')}"
        )
    if running_in_wsl():
        if not wsl_graphics_ready():
            failures.append("WSL 图形运行时不完整；需要 /dev/dxg 与 /usr/lib/wsl/lib 才能启动 Gazebo 相机渲染")
        if not WSL_COMPOSE_FILE.is_file():
            failures.append(f"WSL Compose 覆盖文件缺失: {WSL_COMPOSE_FILE}")
    available_gib = shutil.disk_usage(ROOT).free / (1024**3)
    if available_gib < 40:
        failures.append(f"可用磁盘空间不足 40 GiB，当前为 {available_gib:.1f} GiB")
    try:
        memory_gib = os.sysconf("SC_PAGE_SIZE") * os.sysconf("SC_PHYS_PAGES") / (1024**3)
        if memory_gib < 16:
            warnings.append(f"内存低于建议的 16 GiB，当前为 {memory_gib:.1f} GiB")
    except (AttributeError, OSError, ValueError):
        warnings.append("无法读取宿主机内存大小")
    docker = shutil.which("docker")
    if not docker:
        failures.append("未发现 docker；安装器发布后会负责安装 Docker Engine 与 Compose")
    else:
        result = subprocess.run(
            [docker, "compose", "version"], capture_output=True, text=True, check=False
        )
        if result.returncode != 0:
            failures.append("Docker Compose 插件不可用")

    for warning in warnings:
        print(f"警告: {warning}")
    if failures:
        for failure in failures:
            print(f"失败: {failure}")
        return 1
    print("通过: 宿主机满足单机中制导试验台的基础要求")
    return 0


def compose(arguments: list[str]) -> int:
    docker = shutil.which("docker")
    if not docker:
        raise LabError("未发现 docker；请运行发布包的 install.sh 自动安装，或先安装 Docker Engine")
    env_path = RUNTIME_DIR / ".env"
    if not env_path.is_file():
        raise LabError("未生成运行时配置；请先执行 render")
    command = [
        docker,
        "compose",
        "--project-directory",
        str(ROOT),
        "--env-file",
        str(env_path),
        "-f",
        str(COMPOSE_FILE),
    ]
    if running_in_wsl():
        if not WSL_COMPOSE_FILE.is_file():
            raise LabError(f"WSL Compose 覆盖文件缺失: {WSL_COMPOSE_FILE}")
        command.extend(["-f", str(WSL_COMPOSE_FILE)])
    command.extend(arguments)
    result = subprocess.run(command, check=False)
    if result.returncode != 0:
        raise LabError(f"Docker Compose 执行失败，退出码 {result.returncode}")
    return 0


def ensure_release_images() -> None:
    env_path = RUNTIME_DIR / ".env"
    required: list[tuple[str, str]] = []
    for line in env_path.read_text(encoding="utf-8").splitlines():
        key, separator, reference = line.partition("=")
        if separator and key in IMAGE_KEYS:
            required.append((key, reference))
    if len(required) != len(IMAGE_KEYS):
        raise LabError("运行时镜像引用不完整；请重新执行 render")
    docker = shutil.which("docker")
    assert docker is not None
    missing = [
        key
        for key, reference in required
        if subprocess.run([docker, "image", "inspect", reference], capture_output=True, check=False).returncode != 0
    ]
    if missing:
        raise LabError(f"发布镜像尚未导入: {'、'.join(missing)}；请重新运行安装器或导入发布镜像")


def reset_cold_start_state() -> None:
    """冷启动前删除不能跨控制进程恢复的瞬态状态。"""
    docker = shutil.which("docker")
    assert docker is not None
    result = subprocess.run(
        [
            docker,
            "ps",
            "--quiet",
            "--filter",
            f"label=com.docker.compose.project={COMPOSE_PROJECT_NAME}",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    if result.returncode != 0:
        raise LabError("无法判断试验台是否正在运行，未清理上一轮任务状态")
    if result.stdout.strip():
        return

    removed: list[str] = []
    for name in COLD_START_STATE_FILES:
        path = RUNTIME_DIR / name
        try:
            path.unlink()
        except FileNotFoundError:
            continue
        except OSError as exc:
            raise LabError(f"无法清理上一轮运行状态 {path}: {exc}") from exc
        removed.append(name)
    if removed:
        print(f"冷启动: 已清理上一轮瞬态状态: {'、'.join(removed)}")


def command_up(config_path: Path) -> int:
    if command_doctor() != 0:
        raise LabError("宿主机预检未通过；请先解决上述问题")
    command_render(config_path)
    ensure_release_images()
    reset_cold_start_state()
    return compose(["up", "--detach", "--remove-orphans"])


def command_down() -> int:
    return compose(["down", "--remove-orphans"])


def command_status() -> int:
    return compose(["ps"])


def command_logs() -> int:
    return compose(["logs", "--tail", "200"])


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="单机中制导试验台管理工具")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="部署配置文件")
    subparsers = parser.add_subparsers(dest="command", required=True)
    subparsers.add_parser("init", help="创建部署配置模板")
    subparsers.add_parser("render", help="校验配置并生成运行时文件")
    subparsers.add_parser("doctor", help="检查 Ubuntu 24.04 宿主机基础条件")
    subparsers.add_parser("up", help="生成配置并启动发布包服务")
    subparsers.add_parser("down", help="停止发布包服务")
    subparsers.add_parser("status", help="查看发布包服务状态")
    subparsers.add_parser("logs", help="查看最近 200 行服务日志")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        if args.command == "init":
            return command_init(args.config)
        if args.command == "render":
            return command_render(args.config)
        if args.command == "doctor":
            return command_doctor()
        if args.command == "up":
            return command_up(args.config)
        if args.command == "down":
            return command_down()
        if args.command == "status":
            return command_status()
        return command_logs()
    except LabError as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
