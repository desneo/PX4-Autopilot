#!/usr/bin/env python3
"""在独立 headless Gazebo 中验证靶机 command、仿真时间与模型生命周期。"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import threading
import time


WORLD = "scenario02_target_command_test"
COMMAND = "/scenario/02/target/command"
STATUS = "/scenario/02/target/status"
TRUTH = "/scenario/02/target/trajectory/status"
COLLISION = "/scenario/02/collision/event"
STEP_SECONDS = 0.01
ORIGIN = (32.2178573781, 119.1058778441, 100.0)
EARTH_RADIUS_M = 6_371_000.0


def stop_process(process: subprocess.Popen | None) -> None:
    if process is None or process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=12)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=5)


def prepare_fixture(directory: Path, plugin: Path) -> tuple[Path, Path]:
    assets = directory / "assets"
    metadata = assets / "worlds" / WORLD / "metadata.json"
    metadata.parent.mkdir(parents=True)
    metadata.write_text(json.dumps({
        "origin_elevation_source_m": ORIGIN[2],
        "center_wgs84": {"latitude_deg": ORIGIN[0], "longitude_deg": ORIGIN[1]},
        "tiles": [{"center_enu_m": [0, 0], "size_m": [2000, 2000],
                   "terrain_z_max_m": 80}],
    }))
    for model in ("xiaomotuo", "xiaobianfu"):
        sdf = assets / "models" / "vehicles" / model / "model.sdf"
        sdf.parent.mkdir(parents=True)
        sdf.write_text(f"""<sdf version='1.10'><model name='{model}'>
  <link name='base_link'><visual name='body'><geometry>
    <box><size>1 1 1</size></box>
  </geometry></visual></link>
</model></sdf>""")
    world = directory / "world.sdf"
    world.write_text(f"""<sdf version='1.10'><world name='{WORLD}'>
  <physics name='test' type='ignored'><max_step_size>{STEP_SECONDS}</max_step_size>
    <real_time_factor>0</real_time_factor></physics>
  <gravity>0 0 0</gravity>
  <plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
  <plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
  <plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
  <plugin filename='{plugin}' name='scenario02::TargetTrajectory'/>
</world></sdf>""")
    return assets, world


class CommandHarness:
    def __init__(self):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.empty_pb2 import Empty
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.scene_pb2 import Scene
        from gz.msgs10.stringmsg_pb2 import StringMsg
        from gz.msgs10.world_control_pb2 import WorldControl
        from gz.msgs10.world_stats_pb2 import WorldStatistics
        from gz.transport13 import Node

        self.Boolean, self.Empty, self.Scene = Boolean, Empty, Scene
        self.StringMsg, self.WorldControl = StringMsg, WorldControl
        self.node = Node()
        self.lock = threading.Lock()
        self.statuses: list[dict] = []
        self.truths: list[tuple] = []
        self.poses: dict[str, tuple] = {}
        self.iterations = 0
        self.paused = True
        assert self.node.subscribe(StringMsg, STATUS, self.on_status)
        assert self.node.subscribe(StringMsg, TRUTH, self.on_truth)
        assert self.node.subscribe(Pose_V, f"/world/{WORLD}/pose/info", self.on_pose)
        assert self.node.subscribe(WorldStatistics, f"/world/{WORLD}/stats", self.on_stats)
        self.command_publisher = self.node.advertise(COMMAND, StringMsg)
        self.collision_publisher = self.node.advertise(COLLISION, StringMsg)
        assert self.command_publisher.valid() and self.collision_publisher.valid()

    def on_status(self, message) -> None:
        with self.lock:
            self.statuses.append(json.loads(message.data))

    def on_truth(self, message) -> None:
        values = message.data.split()
        if len(values) in (7, 8) and values[0] == "POSE":
            with self.lock:
                self.truths.append((values[1], *map(float, values[2:6]), bool(int(values[6]))))

    def on_pose(self, message) -> None:
        with self.lock:
            for pose in message.pose:
                self.poses[pose.name] = (
                    pose.position.x, pose.position.y, pose.position.z,
                    pose.orientation.z, pose.orientation.w,
                )

    def on_stats(self, message) -> None:
        with self.lock:
            self.iterations = message.iterations
            self.paused = message.paused

    def wait_for(self, predicate, label: str, *, pump: bool = False, timeout: float = 12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            result = predicate()
            if result:
                return result
            if pump:
                self.step(10)
            time.sleep(0.04)
        with self.lock:
            statuses = self.statuses[-5:]
        raise RuntimeError(f"等待{label}超时；最近状态：{statuses}")

    def step(self, count: int) -> None:
        with self.lock:
            target = self.iterations + count
        request = self.WorldControl(pause=True, multi_step=count)
        ok, response = self.node.request(
            f"/world/{WORLD}/control", request,
            self.WorldControl, self.Boolean, 5000,
        )
        # WorldControl 的应答可能超时，而服务已经执行；以实际迭代数为准，避免重复步进。
        self.wait_for(lambda: self.iterations >= target and self.paused,
                      f"仿真步进结束（目标 {target}，应答 {ok and response.data}）")

    def publish(self, payload: dict, *, collision: bool = False) -> None:
        publisher = self.collision_publisher if collision else self.command_publisher
        assert publisher.publish(self.StringMsg(data=json.dumps(payload))), "发送 command 失败"

    def cursor(self) -> int:
        with self.lock:
            return len(self.statuses)

    def status(self, state: str, cursor: int, *, pump: bool = True) -> dict:
        def match():
            with self.lock:
                return next((item for item in self.statuses[cursor:]
                             if item["state"] == state), None)
        return self.wait_for(match, f"靶机 {state}", pump=pump)

    def truth(self, model: str | None = None) -> tuple:
        with self.lock:
            return next(item for item in reversed(self.truths)
                        if model is None or item[0] == model)

    def model_names(self) -> set[str]:
        ok, scene = self.node.request(
            f"/world/{WORLD}/scene/info", self.Empty(), self.Empty, self.Scene, 5000,
        )
        assert ok, "无法读取 Gazebo scene"
        return {model.name for model in scene.model}

    def start(self, payload: dict) -> None:
        cursor = self.cursor()
        self.publish(payload)
        self.status("running", cursor)
        self.step(20)
        names = self.model_names()
        assert names == {payload["model"]}, f"靶机实体数量或型号错误：{names}"

    def stop(self) -> None:
        cursor = self.cursor()
        self.publish({"command": "stop"})
        self.status("idle", cursor)
        self.wait_for(lambda: not self.model_names(), "靶机实体移除", pump=True)


def drain_packets(receiver: socket.socket, duration: float = .25) -> list[bytes]:
    packets = []
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        try:
            packets.append(receiver.recvfrom(65535)[0])
        except socket.timeout:
            pass
    return packets


def assert_no_telemetry(receiver: socket.socket) -> None:
    drain_packets(receiver)
    assert not drain_packets(receiver, .4), "停止后仍收到 QGC 状态"


def mavlink_payloads(packets: list[bytes]) -> dict[int, list[bytes]]:
    """解析测试 UDP 中的 MAVLink 2 帧，不依赖 pymavlink。"""
    messages: dict[int, list[bytes]] = {}
    for packet in packets:
        offset = 0
        while offset < len(packet):
            assert packet[offset] == 0xFD, "QGC UDP 数据缺少 MAVLink 2 帧头"
            assert len(packet) - offset >= 12, "QGC UDP 帧头或校验和不完整"
            length = packet[offset + 1]
            signed = bool(packet[offset + 2] & 1)
            frame_size = 12 + length + (13 if signed else 0)
            assert len(packet) - offset >= frame_size, "QGC UDP 帧被截断"
            assert packet[offset + 5] == 200, "QGC UDP 靶机 SYSID 错误"
            message_id = int.from_bytes(packet[offset + 7:offset + 10], "little")
            payload = packet[offset + 10:offset + 10 + length]
            messages.setdefault(message_id, []).append(payload)
            offset += frame_size
    return messages


def assert_telemetry_heading(
    receiver: socket.socket, expected_heading: float, speed: float,
    start: tuple, end: tuple,
) -> None:
    # 清空替换前的积压报文，再读取当前会话实际发出的 UDP 帧。
    drain_packets(receiver)
    messages = mavlink_payloads(drain_packets(receiver, .5))
    assert messages.get(30), "运行中未收到 QGC ATTITUDE"
    assert messages.get(33), "运行中未收到 QGC GLOBAL_POSITION_INT"
    actual_heading = math.degrees(math.atan2(end[1] - start[1], end[2] - start[2])) % 360
    assert abs((actual_heading - expected_heading + 180) % 360 - 180) < 1e-5, "实际轨迹航向错误"
    expected_yaw = math.radians((actual_heading + 180) % 360 - 180)
    for payload in messages[30]:
        _boot, roll, pitch, yaw, roll_rate, pitch_rate, yaw_rate = struct.unpack(
            "<Iffffff", payload.ljust(28, b"\0"),
        )
        assert abs(yaw - expected_yaw) < 1e-6, (
            f"QGC ATTITUDE yaw 与实际轨迹不符：{yaw}，期望 {expected_yaw}"
        )
        assert (roll, pitch, roll_rate, pitch_rate, yaw_rate) == (0.,) * 5
    for payload in messages[33]:
        _boot, _lat, _lon, _alt, _relative_alt, north, east, down, heading = struct.unpack(
            "<IiiiihhhH", payload.ljust(28, b"\0"),
        )
        assert abs((heading / 100 - actual_heading + 180) % 360 - 180) < .011, (
            "QGC GLOBAL_POSITION_INT.hdg 与实际轨迹不符"
        )
        assert abs(north / 100 - speed * math.cos(math.radians(actual_heading))) < .011
        assert abs(east / 100 - speed * math.sin(math.radians(actual_heading))) < .011
        assert down == 0, "QGC 直平飞速度包含垂直分量"


def verify(harness: CommandHarness, receiver: socket.socket) -> None:
    # 已移除的 mode="continuous" 与 trajectory="continuous" 均须被拒绝。
    for rejected_payload in (
        {
            "command": "start", "mode": "continuous", "model": "xiaomotuo",
            "speed": 35, "altitude": 220, "heading": 73.5,
            "latitude": ORIGIN[0], "longitude": ORIGIN[1],
        },
        {
            "command": "start", "model": "xiaomotuo", "count": 1,
            "trajectory": "continuous", "speed": 35, "altitude": 220,
            "distance": 200, "direction": "east_west",
            "formation_enabled": False, "lateral_spacing": 0, "altitude_step": 0,
        },
    ):
        cursor = harness.cursor()
        harness.publish(rejected_payload)
        rejected = harness.status("error", cursor, pump=False)
        assert rejected.get("error"), "已移除的 continuous 请求未被拒绝"
        assert harness.model_names() == set(), "被拒绝的请求不应生成模型"

    # 单靶直线飞行：从东向西飞至场景边界 x=-1000 后停在边界等待；验证暂停/恢复、重复启动拒绝和 QGC 遥测。
    legacy = {"command": "start", "model": "xiaomotuo", "speed": 65,
              "altitude": 220, "distance": 100, "direction": "east_west"}
    harness.start(legacy)
    start = harness.truth()
    assert abs(start[1] - 100) < 30 and abs(start[2]) < 1e-6 and not start[5]
    harness.step(100)
    mid = harness.truth()
    harness.wait_for(lambda: "xiaomotuo" in harness.poses, "实际模型位姿")
    pose = harness.poses["xiaomotuo"]
    assert math.dist(pose[:3], mid[1:4]) < 4, "实际模型位姿与航迹状态不符"
    assert_telemetry_heading(receiver, 270, 65, start, mid)

    before_pause = harness.truth()
    time.sleep(.3)
    assert harness.truth() == before_pause, "暂停时靶机仍在移动"
    harness.step(100)
    assert harness.truth()[1] < before_pause[1] - 50, "恢复后靶机未继续飞行"

    cursor = harness.cursor()
    harness.publish(legacy)
    response = harness.status("running", cursor, pump=False)
    assert "先终止" in response["message"], "运行中重复启动未被拒绝"

    harness.step(1800)
    endpoint = harness.truth()
    assert abs(endpoint[1] + 1000.0) < 1e-6 and abs(endpoint[2]) < 1e-6
    assert endpoint[4:] == (0., True), f"直线飞行未在场景边界停止：{endpoint}"
    harness.step(200)
    assert harness.truth() == endpoint, "直线飞行到达场景边界后未原位等待"
    harness.stop()
    assert_no_telemetry(receiver)

    # 单靶小蝙蝠碰撞后立即停 QGC 遥测并失控坠毁，触地 0 秒移除模型回到 idle。
    harness.start({"command": "start", "model": "xiaobianfu", "speed": 18,
                   "altitude": 220, "distance": 200, "direction": "northeast_45"})
    start = harness.truth()
    harness.step(100)
    assert_telemetry_heading(receiver, 225, 18, start, harness.truth())
    pre_crash_pose = harness.poses["xiaobianfu"]
    cursor = harness.cursor()
    harness.publish({
        "collision_type": "px4_target", "entity_1": "rocket_two_axis_pod_1",
        "entity_2": "xiaobianfu", "relative_speed_m_s": 42,
    }, collision=True)
    harness.status("collided", cursor, pump=False)
    assert_no_telemetry(receiver)
    harness.step(50)
    falling_pose = harness.poses["xiaobianfu"]
    assert falling_pose[2] < pre_crash_pose[2] - 1.0, "碰撞后靶机未进入下坠"
    harness.step(700)
    harness.status("idle", cursor, pump=True)
    assert harness.model_names() == set(), "触地坠毁后模型未立即移除"
    assert_no_telemetry(receiver)

    # 任意方位角 (60°) + 左侧偏离中心 300 m 直线飞行：验证起点、最近掠过距离、航向与边界停止。
    offset_line = {
        "command": "start", "model": "xiaomotuo", "count": 1,
        "trajectory": "line", "speed": 65, "altitude": 220,
        "distance": 600, "azimuth_deg": 60.0,
        "pass_side": "left", "pass_offset_m": 300.0,
        "formation_enabled": False, "lateral_spacing": 0, "altitude_step": 0,
    }
    cursor = harness.cursor()
    harness.publish(offset_line)
    harness.status("running", cursor)
    harness.step(10)
    offset_start = harness.truth("xiaomotuo")
    # 60° 距离 600 m，偏离左侧 300 m -> alpha = asin(0.5) = 30°，航向 = (240 - 30) = 210°
    harness.step(100)
    offset_mid = harness.truth("xiaomotuo")
    assert_telemetry_heading(receiver, 210.0, 65, offset_start, offset_mid)
    harness.step(3000)
    offset_end = harness.truth("xiaomotuo")
    assert offset_end[4:] == (0., True), f"偏离中心直线飞行未在场景边界停止：{offset_end}"
    assert -1000.0 - 1e-5 <= offset_end[1] <= 1000.0 + 1e-5
    assert -1000.0 - 1e-5 <= offset_end[2] <= 1000.0 + 1e-5
    assert abs(abs(offset_end[1]) - 1000.0) < 1e-3 or abs(abs(offset_end[2]) - 1000.0) < 1e-3
    # 验证整条直线到中心 (0,0) 的垂直距离恰好为 300 m
    dx = offset_end[1] - offset_start[1]
    dy = offset_end[2] - offset_start[2]
    perp_dist = abs(offset_start[1] * dy - offset_start[2] * dx) / math.hypot(dx, dy)
    assert abs(perp_dist - 300.0) < 1e-2, f"偏离中心最近垂直距离错误：{perp_dist}"
    harness.stop()
    assert_no_telemetry(receiver)

    # 多机东北45度直线飞行：外侧成员触及边界 y=-1000 即整组停止，全部成员不越界。
    ne_line = {
        "command": "start", "model": "xiaomotuo", "count": 2,
        "trajectory": "line", "speed": 65, "altitude": 220,
        "distance": 200, "direction": "northeast_45",
        "formation_enabled": True, "lateral_spacing": 40, "altitude_step": 0,
    }
    cursor = harness.cursor()
    harness.publish(ne_line)
    harness.status("running", cursor)
    harness.step(2700)
    leader_end = harness.truth("xiaomotuo")
    wing_end = harness.truth("xiaomotuo_2")
    expected_leader = -1000.0 + 40.0 * math.sqrt(0.5)
    assert leader_end[4:] == (0., True) and wing_end[4:] == (0., True)
    assert abs(leader_end[1] - expected_leader) < 1e-4
    assert abs(leader_end[2] - expected_leader) < 1e-4
    assert abs(wing_end[2] + 1000.0) < 1e-4
    assert -1000.0 - 1e-6 <= wing_end[1] <= 1000.0
    harness.stop()
    assert_no_telemetry(receiver)

    # 正弦摆动推进至按振幅和编队偏移内缩后的场景边界并停止，不越出边界。
    sine_group = {
        "command": "start", "model": "xiaomotuo", "count": 2,
        "trajectory": "sine", "speed": 65, "altitude": 220,
        "distance": 200, "direction": "east_west",
        "amplitude": 50, "wavelength": 400,
        "formation_enabled": True, "lateral_spacing": 20, "altitude_step": 0,
    }
    cursor = harness.cursor()
    harness.publish(sine_group)
    harness.status("running", cursor)
    harness.step(2600)
    sine_leader = harness.truth("xiaomotuo")
    sine_wing = harness.truth("xiaomotuo_2")
    assert sine_leader[4:] == (0., True) and sine_wing[4:] == (0., True)
    assert -1000.0 - 1e-6 <= sine_leader[1] <= -900.0
    assert -1000.0 - 1e-6 <= sine_wing[1] <= -900.0
    assert abs(sine_leader[2]) <= 1000.0 and abs(sine_wing[2]) <= 1000.0
    harness.stop()
    assert_no_telemetry(receiver)

    # 新 GUI 协议实际生成四架模型，并保持圆形编队的横向间距和高度差。
    group = {
        "command": "start", "model": "xiaomotuo", "count": 4,
        "trajectory": "circle", "speed": 35, "altitude": 250,
        "distance": 200, "direction": "east_west",
        "formation_enabled": True, "lateral_spacing": 20,
        "altitude_step": 5, "radius": 100, "clockwise": True,
    }
    cursor = harness.cursor()
    harness.publish(group)
    running = harness.status("running", cursor)
    expected_models = {
        "xiaomotuo", "xiaomotuo_2", "xiaomotuo_3", "xiaomotuo_4",
    }
    assert set(running["target_models"]) == expected_models
    harness.step(50)
    assert harness.model_names() == expected_models, "四机编队模型未完整生成"
    leader = harness.truth("xiaomotuo")
    for index in range(2, 5):
        member = harness.truth(f"xiaomotuo_{index}")
        assert abs(member[3] - leader[3] - (index - 1) * 5) < 1e-6
        assert abs(math.hypot(member[1] - leader[1], member[2] - leader[2])
                   - (index - 1) * 20) < 1e-4

    cursor = harness.cursor()
    harness.publish({
        "collision_type": "px4_target",
        "entity_1": "rocket_two_axis_pod_1",
        "entity_2": "xiaomotuo_3",
        "relative_speed_m_s": 42,
    }, collision=True)
    crashing_status = harness.status("running", cursor, pump=False)
    assert crashing_status["targets"][2]["state"] == "crashing"
    before_fall = harness.poses["xiaomotuo_3"]
    moving = harness.poses["xiaomotuo"]
    harness.step(100)
    assert harness.poses["xiaomotuo_3"][2] < before_fall[2] - 2.0, "编队受损成员未开始坠落"
    assert math.dist(harness.poses["xiaomotuo"][:3], moving[:3]) > 10
    # 推进至 xiaomotuo_3 触地，验证仅移除该成员，其余三架继续运行。
    destroyed_cursor = harness.cursor()
    harness.step(900)
    def third_destroyed():
        with harness.lock:
            for item in harness.statuses[destroyed_cursor:]:
                targets = item.get("targets", [])
                if len(targets) == 4 and targets[2].get("state") == "destroyed":
                    return item
        return None
    destroyed_status = harness.wait_for(third_destroyed, "编队成员触地销毁状态", pump=True)
    assert set(destroyed_status["target_models"]) == {
        "xiaomotuo", "xiaomotuo_2", "xiaomotuo_4",
    }
    assert harness.model_names() == {
        "xiaomotuo", "xiaomotuo_2", "xiaomotuo_4",
    }, "编队触地成员未立即从 Gazebo 移除"
    harness.stop()
    assert_no_telemetry(receiver)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plugin-dir", type=Path,
                        default=Path(__file__).resolve().parent / "gui/build/target-system-plugins")
    args = parser.parse_args()
    plugin = args.plugin_dir.resolve() / "libTargetTrajectory.so"
    if not plugin.is_file():
        parser.error(f"找不到航迹插件：{plugin}，请先构建 TargetTrajectory")
    os.environ.update({"GZ_PARTITION": f"scenario02_target_command_test_{os.getpid()}", "GZ_IP": "127.0.0.1"})
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(("127.0.0.1", 0))
    receiver.settimeout(.05)
    server = manager = None
    with tempfile.TemporaryDirectory(prefix="scenario02_target_command_") as temporary:
        directory = Path(temporary)
        assets, world = prepare_fixture(directory, plugin)
        harness = CommandHarness()
        with (directory / "server.log").open("w+") as server_log, (directory / "manager.log").open("w+") as manager_log:
            try:
                server = subprocess.Popen(["gz", "sim", "-s", "-v2", str(world)],
                                          stdout=server_log, stderr=subprocess.STDOUT)
                harness.wait_for(lambda: f"/world/{WORLD}/control" in harness.node.service_list(), "Gazebo 控制服务")
                harness.step(1)
                manager = subprocess.Popen([
                    "python3", "-u", str(Path(__file__).resolve().parent / "target_manager.py"),
                    "--world", WORLD, "--runtime-dir", str(directory / "runtime"),
                    "--assets-root", str(assets), "--qgc-address", f"127.0.0.1:{receiver.getsockname()[1]}",
                ], stdout=manager_log, stderr=subprocess.STDOUT)
                harness.wait_for(harness.command_publisher.has_connections, "靶机 command 订阅")
                # 首次 idle 可能早于 transport 握手；通过无副作用 stop 确认双向就绪。
                def ready():
                    with harness.lock:
                        if harness.statuses:
                            return True
                    harness.publish({"command": "stop"})
                    return False
                harness.wait_for(ready, "靶机管理服务就绪")
                verify(harness, receiver)
                print("靶机 command headless 集成测试通过：单靶兼容、四机编队、轨迹、QGC、碰撞和清理")
            except Exception:
                print(f"进程退出状态：Gazebo={server.poll() if server else None}，"
                      f"靶机管理服务={manager.poll() if manager else None}")
                for title, log in (("Gazebo", server_log), ("靶机管理服务", manager_log)):
                    log.flush()
                    log.seek(0)
                    print(f"{title}日志：\n{log.read()}")
                raise
            finally:
                stop_process(manager)
                stop_process(server)
                receiver.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
