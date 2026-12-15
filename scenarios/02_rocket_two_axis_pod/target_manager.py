#!/usr/bin/env python3
"""场景 02 靶机管理服务：场景航迹控制与 QGC 状态。"""

from __future__ import annotations

import argparse
import copy
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
import signal
import socket
import struct
import subprocess
import threading
import time
import xml.etree.ElementTree as ET


COMMAND_TOPIC = "/scenario/02/target/command"
STATUS_TOPIC = "/scenario/02/target/status"
TRAJECTORY_COMMAND_TOPIC = "/scenario/02/target/trajectory/command"
TRAJECTORY_STATUS_TOPIC = "/scenario/02/target/trajectory/status"
COLLISION_EVENT_TOPIC = "/scenario/02/collision/event"
EARTH_RADIUS_M = 6_371_000.0
CRASH_GRAVITY_M_S2 = 9.81
CRASH_DRAG_COEFF = 0.015
CRASH_HORIZONTAL_RETENTION = 0.75
CRASH_INITIAL_VZ_M_S = -2.0
MODEL_RULES = {
    "xiaomotuo": {"display": "小摩托", "speed": (25.0, 65.0)},
    "xiaobianfu": {"display": "小蝙蝠", "speed": (10.0, 30.0)},
}
DIRECTIONS = {
    "east_west": {"display": "从东向西", "unit": (1.0, 0.0), "heading": 270.0},
    "northeast_45": {
        "display": "从东北45度",
        "unit": (math.sqrt(0.5), math.sqrt(0.5)),
        "heading": 225.0,
    },
}
DIRECTION_AZIMUTHS = {
    "east_west": 90.0,
    "northeast_45": 45.0,
}
PASS_SIDES = {"left", "right"}


def _snap_zero(value: float) -> float:
    return 0.0 if abs(value) < 1e-12 else value


def trajectory_geometry(
    azimuth_deg: float,
    distance: float,
    pass_side: str = "left",
    pass_offset_m: float = 0.0,
) -> tuple[tuple[float, float], float]:
    """根据相对中心方位角（北0东90）、距离和掠过侧/最近偏离距离计算起点与航向角。"""
    rad = math.radians(azimuth_deg % 360.0)
    ux = _snap_zero(math.sin(rad))
    uy = _snap_zero(math.cos(rad))
    source_xy = (distance * ux, distance * uy)

    t0x, t0y = -ux, -uy
    nlx, nly = -t0y, t0x  # 沿靶机来袭/飞行方向看的左侧单位法向量
    if pass_offset_m == 0.0:
        tx, ty = t0x, t0y
    else:
        sign = 1.0 if pass_side == "left" else -1.0
        alpha = math.asin(pass_offset_m / distance)
        cos_a, sin_a = math.cos(alpha), math.sin(alpha)
        tx = _snap_zero(cos_a * t0x + sign * sin_a * nlx)
        ty = _snap_zero(cos_a * t0y + sign * sin_a * nly)
    heading_deg = math.degrees(math.atan2(tx, ty)) % 360.0
    return source_xy, heading_deg


def coordinate_offset(
    latitude_deg: float, longitude_deg: float, east_m: float, north_m: float
) -> tuple[float, float]:
    latitude = latitude_deg + math.degrees(north_m / EARTH_RADIUS_M)
    longitude = longitude_deg + math.degrees(
        east_m / (EARTH_RADIUS_M * math.cos(math.radians(latitude_deg)))
    )
    return latitude, longitude


def parse_station(value: str) -> tuple[str, int]:
    host, separator, port_text = value.strip().rpartition(":")
    if not separator or not host:
        raise ValueError("地面站地址格式应为 主机:端口")
    try:
        port = int(port_text)
    except ValueError as error:
        raise ValueError("地面站端口必须是整数") from error
    if not 1 <= port <= 65535:
        raise ValueError("地面站端口必须在 1～65535 范围内")
    try:
        address = socket.getaddrinfo(
            host, port, family=socket.AF_INET, type=socket.SOCK_DGRAM
        )[0][4]
    except socket.gaierror as error:
        raise ValueError(f"无法解析地面站地址 {host}：{error}") from error
    return address[0], port


@dataclass(frozen=True)
class TargetConfig:
    model: str
    speed: float
    altitude: float
    distance: float = 0.0
    direction: str = ""
    entity_name: str = ""
    system_id: int = 0
    source_xy_override: tuple[float, float] | None = None
    endpoint_xy: tuple[float, float] = (0.0, 0.0)
    azimuth_deg: float | None = None
    pass_side: str = "left"
    pass_offset_m: float = 0.0

    @property
    def resolved_azimuth_deg(self) -> float:
        if self.azimuth_deg is not None:
            return self.azimuth_deg % 360.0
        return DIRECTION_AZIMUTHS[self.direction]

    @property
    def source_xy(self) -> tuple[float, float]:
        if self.source_xy_override is not None:
            return self.source_xy_override
        source, _ = trajectory_geometry(
            self.resolved_azimuth_deg,
            self.distance,
            self.pass_side,
            self.pass_offset_m,
        )
        return source

    @property
    def heading(self) -> float:
        _, heading_deg = trajectory_geometry(
            self.resolved_azimuth_deg,
            self.distance,
            self.pass_side,
            self.pass_offset_m,
        )
        return heading_deg

    @property
    def yaw(self) -> float:
        return math.radians(90.0 - self.heading)

    @property
    def velocity_unit(self) -> tuple[float, float]:
        heading = math.radians(self.heading)
        return math.sin(heading), math.cos(heading)

    @property
    def model_name(self) -> str:
        return self.entity_name or self.model


@dataclass(frozen=True)
class TargetGroupConfig:
    model: str
    trajectory: str
    count: int
    speed: float
    altitude: float
    distance: float
    direction: str = ""
    radius: float = 0.0
    clockwise: bool = True
    amplitude: float = 0.0
    wavelength: float = 0.0
    lateral_spacing: float = 0.0
    altitude_step: float = 0.0
    endpoint_xy: tuple[float, float] = (0.0, 0.0)
    azimuth_deg: float | None = None
    pass_side: str = "left"
    pass_offset_m: float = 0.0
    members: tuple[TargetConfig, ...] = ()

    @property
    def resolved_azimuth_deg(self) -> float:
        if self.azimuth_deg is not None:
            return self.azimuth_deg % 360.0
        return DIRECTION_AZIMUTHS[self.direction]

    @property
    def heading(self) -> float:
        _, heading_deg = trajectory_geometry(
            self.resolved_azimuth_deg,
            self.distance,
            self.pass_side,
            self.pass_offset_m,
        )
        return heading_deg

    @property
    def source_xy(self) -> tuple[float, float]:
        source, _ = trajectory_geometry(
            self.resolved_azimuth_deg,
            self.distance,
            self.pass_side,
            self.pass_offset_m,
        )
        return source


class TerrainMap:
    def __init__(self, metadata_path: Path, assets_dir: Path):
        self.metadata = json.loads(metadata_path.read_text())
        self.assets_dir = assets_dir
        self.origin_elevation = float(self.metadata["origin_elevation_source_m"])
        self.center_latitude = float(self.metadata["center_wgs84"]["latitude_deg"])
        self.center_longitude = float(self.metadata["center_wgs84"]["longitude_deg"])
        self.tiles = self.metadata["tiles"]
        self._tile_mesh_cache: dict[
            str,
            list[tuple[
                tuple[float, float, float],
                tuple[float, float, float],
                tuple[float, float, float],
                float, float, float, float,
            ]] | None,
        ] = {}

    @property
    def bounds_enu(self) -> tuple[float, float, float, float]:
        """返回场景地形 ENU 边界 (min_x, min_y, max_x, max_y)。"""
        metadata = getattr(self, "metadata", None)
        if isinstance(metadata, dict):
            raw = metadata.get("terrain_bounds_enu_m")
            if isinstance(raw, (list, tuple)) and len(raw) == 4:
                values = tuple(float(v) for v in raw)
                if (
                    all(math.isfinite(v) for v in values)
                    and values[0] < values[2]
                    and values[1] < values[3]
                ):
                    return values
        tiles = getattr(self, "tiles", None) or ()
        if not tiles:
            raise ValueError("地形元数据缺少场景边界或瓦片定义")
        min_x = min(
            float(tile["center_enu_m"][0]) - float(tile["size_m"][0]) / 2.0
            for tile in tiles
        )
        max_x = max(
            float(tile["center_enu_m"][0]) + float(tile["size_m"][0]) / 2.0
            for tile in tiles
        )
        min_y = min(
            float(tile["center_enu_m"][1]) - float(tile["size_m"][1]) / 2.0
            for tile in tiles
        )
        max_y = max(
            float(tile["center_enu_m"][1]) + float(tile["size_m"][1]) / 2.0
            for tile in tiles
        )
        return min_x, min_y, max_x, max_y

    def _tile(self, x: float, y: float) -> dict:
        for tile in self.tiles:
            center_x, center_y = tile["center_enu_m"]
            size_x, size_y = tile["size_m"]
            if (
                center_x - size_x / 2 <= x <= center_x + size_x / 2
                and center_y - size_y / 2 <= y <= center_y + size_y / 2
            ):
                return tile
        raise ValueError(f"坐标 ({x:.1f}, {y:.1f}) 超出地形范围")

    def _tile_optional(self, x: float, y: float) -> dict | None:
        try:
            return self._tile(x, y)
        except ValueError:
            return None

    def _resolve_tile_mesh(self, tile: dict) -> Path | None:
        mesh_uri = tile.get("mesh_uri")
        if not isinstance(mesh_uri, str) or not mesh_uri:
            return None
        candidates = (
            self.assets_dir.parent / mesh_uri,
            self.assets_dir / Path(mesh_uri).name,
        )
        for path in candidates:
            if path.is_file():
                return path
        return None

    def _load_tile_triangles(self, tile: dict):
        name = str(tile.get("name", tile.get("mesh_uri", "")))
        if name in self._tile_mesh_cache:
            return self._tile_mesh_cache[name]
        mesh_path = self._resolve_tile_mesh(tile)
        if mesh_path is None:
            self._tile_mesh_cache[name] = None
            return None
        try:
            root = ET.parse(mesh_path).getroot()
            for item in root.iter():
                item.tag = item.tag.rsplit("}", 1)[-1]
            mesh = root.find("library_geometries/geometry/mesh")
            if mesh is None:
                self._tile_mesh_cache[name] = None
                return None
            triangles_out = []
            for primitive in mesh.findall("triangles"):
                inputs = primitive.findall("input")
                vertex = next(
                    (item for item in inputs if item.get("semantic") == "VERTEX"),
                    None,
                )
                if vertex is None:
                    continue
                vertices_id = vertex.get("source", "").lstrip("#")
                vertices = mesh.find(f"vertices[@id='{vertices_id}']")
                position = (
                    vertices.find("input[@semantic='POSITION']")
                    if vertices is not None else None
                )
                if position is None:
                    continue
                source_id = position.get("source", "").lstrip("#")
                source = mesh.find(f"source[@id='{source_id}']")
                array = source.find("float_array") if source is not None else None
                if array is None or not array.text:
                    continue
                values = [float(v) for v in array.text.split()]
                coords = [
                    (values[i], values[i + 1], values[i + 2])
                    for i in range(0, len(values) - 2, 3)
                ]
                input_stride = max(int(item.get("offset", "0")) for item in inputs) + 1
                vertex_offset = int(vertex.get("offset", "0"))
                raw_indices = [
                    int(v) for v in (primitive.findtext("p") or "").split()
                ]
                indices = raw_indices[vertex_offset::input_stride]
                for i in range(0, len(indices) - 2, 3):
                    a = coords[indices[i]]
                    b = coords[indices[i + 1]]
                    c = coords[indices[i + 2]]
                    triangles_out.append((
                        a, b, c,
                        min(a[0], b[0], c[0]),
                        max(a[0], b[0], c[0]),
                        min(a[1], b[1], c[1]),
                        max(a[1], b[1], c[1]),
                    ))
            result = triangles_out or None
        except (ET.ParseError, OSError, ValueError, IndexError):
            result = None
        self._tile_mesh_cache[name] = result
        return result

    def ground_height(self, x: float, y: float) -> float:
        """返回指定 ENU 坐标处的精确地形表面高度（米），缺省优雅回退。"""
        tile = self._tile_optional(x, y)
        if tile is None:
            return 0.0
        triangles = self._load_tile_triangles(tile)
        if triangles:
            center_x, center_y = tile["center_enu_m"]
            lx, ly = x - float(center_x), y - float(center_y)
            best_height: float | None = None
            for a, b, c, min_x, max_x, min_y, max_y in triangles:
                if lx < min_x - 1e-6 or lx > max_x + 1e-6 or ly < min_y - 1e-6 or ly > max_y + 1e-6:
                    continue
                denom = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
                if abs(denom) < 1e-12:
                    continue
                u = ((b[1] - c[1]) * (lx - c[0]) + (c[0] - b[0]) * (ly - c[1])) / denom
                v = ((c[1] - a[1]) * (lx - c[0]) + (a[0] - c[0]) * (ly - c[1])) / denom
                if min(u, v, 1.0 - u - v) >= -1e-6:
                    height = u * a[2] + v * b[2] + (1.0 - u - v) * c[2]
                    if best_height is None or height > best_height:
                        best_height = height
            if best_height is not None:
                return float(best_height)
        if "terrain_z_min_m" in tile:
            return float(tile["terrain_z_min_m"])
        return 0.0

    def maximum_route_height(
        self, start: tuple[float, float], end: tuple[float, float]
    ) -> float:
        distance = math.dist(start, end)
        count = max(1, math.ceil(distance / 100.0))
        maximum = -math.inf
        for index in range(count + 1):
            fraction = index / count
            x = start[0] + (end[0] - start[0]) * fraction
            y = start[1] + (end[1] - start[1]) * fraction
            maximum = max(maximum, float(self._tile(x, y)["terrain_z_max_m"]))
        return maximum


def _terrain_ground_z(terrain: object, x: float, y: float) -> float:
    getter = getattr(terrain, "ground_height", None)
    if callable(getter):
        try:
            height = float(getter(x, y))
            if math.isfinite(height):
                return height
        except (ValueError, TypeError, OSError):
            pass
    return 0.0


def predict_crash_ground_z(
    terrain: object,
    x: float,
    y: float,
    z: float,
    vx: float,
    vy: float,
) -> float:
    """用与 TargetTrajectory 一致的弹道参数预估落点，查询落点地面高度。"""
    cx, cy, cz = x, y, z
    cvx = vx * CRASH_HORIZONTAL_RETENTION
    cvy = vy * CRASH_HORIZONTAL_RETENTION
    cvz = CRASH_INITIAL_VZ_M_S
    dt = 0.1
    ground = _terrain_ground_z(terrain, cx, cy)
    if cz <= ground:
        return ground
    for _ in range(600):
        speed = math.sqrt(cvx * cvx + cvy * cvy + cvz * cvz)
        ax = -CRASH_DRAG_COEFF * speed * cvx
        ay = -CRASH_DRAG_COEFF * speed * cvy
        az = -CRASH_GRAVITY_M_S2 - CRASH_DRAG_COEFF * speed * cvz
        cvx += ax * dt
        cvy += ay * dt
        cvz += az * dt
        cx += cvx * dt
        cy += cvy * dt
        cz += cvz * dt
        ground = _terrain_ground_z(terrain, cx, cy)
        if cz <= ground:
            return ground
    return ground


def _resolve_azimuth(payload: dict) -> tuple[float, str]:
    """解析起始方位角（优先 azimuth_deg，兼容旧 direction）。"""
    if "azimuth_deg" in payload and payload["azimuth_deg"] is not None:
        azimuth = _finite_number(payload, "azimuth_deg", "起始方位角")
        if not 0.0 <= azimuth <= 360.0:
            raise ValueError("起始方位角必须在 0～360 度")
        return azimuth % 360.0, ""
    direction = str(payload.get("direction", ""))
    if direction in DIRECTION_AZIMUTHS:
        return DIRECTION_AZIMUTHS[direction], direction
    raise ValueError("起始方位角或来源方向无效")


def _resolve_pass_offset(
    payload: dict, distance: float, *, stationary: bool,
) -> tuple[str, float]:
    """解析掠过中心侧与偏离中心最近垂直距离。"""
    pass_side = str(payload.get("pass_side", "left"))
    if pass_side not in PASS_SIDES:
        raise ValueError("掠过中心侧必须选择 left 或 right")
    has_offset = "pass_offset_m" in payload and payload["pass_offset_m"] is not None
    pass_offset_m = (
        _finite_number(payload, "pass_offset_m", "偏离中心距离")
        if has_offset else 0.0
    )
    if stationary:
        if pass_offset_m != 0.0:
            raise ValueError("定点悬停不支持设置偏离中心距离")
        return "left", 0.0
    if not 0.0 <= pass_offset_m < distance:
        raise ValueError("偏离中心距离必须大于等于 0 且小于起始距离")
    return pass_side, pass_offset_m


def boundary_endpoint_xy(
    terrain: object,
    start_xy: tuple[float, float],
    heading_deg: float,
    *,
    count: int = 1,
    lateral_spacing: float = 0.0,
    amplitude: float = 0.0,
    wavelength: float = 0.0,
) -> tuple[float, float]:
    """计算任意航向的直线或正弦航迹在场景边界内的终点，保证全编队及摆幅不越界。"""
    min_x, min_y, max_x, max_y = terrain.bounds_enu
    start_x, start_y = start_xy
    if not (min_x <= start_x <= max_x and min_y <= start_y <= max_y):
        raise ValueError(f"坐标 ({start_x:.1f}, {start_y:.1f}) 超出地形范围")

    heading_rad = math.radians(heading_deg % 360.0)
    tangent_x = _snap_zero(math.sin(heading_rad))
    tangent_y = _snap_zero(math.cos(heading_rad))
    normal_x, normal_y = -tangent_y, tangent_x

    offsets = [index * lateral_spacing for index in range(count)]
    v_min = -amplitude + min(offsets)
    v_max = amplitude + max(offsets)

    pad_forward = 0.0
    if amplitude > 0.0 and wavelength > 0.0:
        max_slope = amplitude * 2.0 * math.pi / wavelength
        sin_alpha = max_slope / math.hypot(1.0, max_slope)
        pad_forward = max(abs(offset) for offset in offsets) * sin_alpha

    u_max = math.inf
    for start_coord, t_comp, n_comp, lower, upper in (
        (start_x, tangent_x, normal_x, min_x, max_x),
        (start_y, tangent_y, normal_y, min_y, max_y),
    ):
        n_low = min(v_min * n_comp, v_max * n_comp)
        n_high = max(v_min * n_comp, v_max * n_comp)
        if abs(t_comp) < 1e-12:
            if start_coord + n_low < lower or start_coord + n_high > upper:
                raise ValueError("航线横向偏移或摆动振幅超出场景边界")
            continue
        if t_comp < 0.0:
            u_max = min(u_max, (lower - start_coord - n_low) / t_comp)
        else:
            u_max = min(u_max, (upper - start_coord - n_high) / t_comp)

    length = u_max - pad_forward
    if not math.isfinite(length) or length <= 0.0:
        raise ValueError("航线受场景边界、摆动振幅或编队偏移限制，无法生成有效航段")

    def envelope_inside(axial_length: float) -> bool:
        u_end = axial_length + pad_forward
        for v in (v_min, v_max):
            ex = start_x + tangent_x * u_end + normal_x * v
            ey = start_y + tangent_y * u_end + normal_y * v
            if ex < min_x or ex > max_x or ey < min_y or ey > max_y:
                return False
        return True

    if not envelope_inside(length):
        eps = max(1e-9, abs(length) * 1e-12)
        for _ in range(16):
            candidate = length - eps
            if candidate <= 0.0:
                raise ValueError("航线受场景边界、摆动振幅或编队偏移限制，无法生成有效航段")
            if envelope_inside(candidate):
                length = candidate
                break
            eps *= 2.0
        else:
            raise ValueError("航线受场景边界、摆动振幅或编队偏移限制，无法生成有效航段")

    return start_x + tangent_x * length, start_y + tangent_y * length


def validate_config(
    payload: dict,
    terrain: TerrainMap,
    *,
    stationary: bool = False,
    check_route: bool = True,
) -> TargetConfig:
    model = str(payload.get("model", ""))
    if model not in MODEL_RULES:
        raise ValueError("靶机型号必须选择小摩托或小蝙蝠")
    mode = payload.get("mode", "center_pass")
    if mode != "center_pass":
        raise ValueError("不支持的靶机模式，已移除 continuous 模式")
    if stationary:
        payload = {"speed": 0.0, **payload}
    fields = ("speed", "altitude", "distance")
    try:
        if any(isinstance(payload[field], bool) for field in fields):
            raise ValueError("不能使用布尔值")
        values = [float(payload[field]) for field in fields]
    except (KeyError, TypeError, ValueError, OverflowError) as error:
        raise ValueError("速度、海拔高度及航迹参数必须完整且为有效数值") from error
    if not all(math.isfinite(value) for value in values):
        raise ValueError("速度、海拔高度及航迹参数必须是有限数值")
    speed, altitude, distance = values
    minimum_speed, maximum_speed = MODEL_RULES[model]["speed"]
    if stationary and speed != 0.0:
        raise ValueError("定点悬停速度必须为 0，或省略 speed")
    if not stationary and not minimum_speed <= speed <= maximum_speed:
        raise ValueError(
            f"{MODEL_RULES[model]['display']}巡航速度必须在 "
            f"{minimum_speed:g}～{maximum_speed:g} m/s"
        )
    if not 100 <= distance <= 10000:
        raise ValueError("来源距离必须在 100～10000 米")
    azimuth_deg, direction = _resolve_azimuth(payload)
    pass_side, pass_offset_m = _resolve_pass_offset(
        payload, distance, stationary=stationary,
    )
    source, heading_deg = trajectory_geometry(
        azimuth_deg, distance, pass_side, pass_offset_m,
    )
    endpoint = source if stationary else (
        boundary_endpoint_xy(terrain, source, heading_deg) if check_route else source
    )
    if check_route:
        minimum_altitude = (
            terrain.origin_elevation
            + terrain.maximum_route_height(source, endpoint)
            + 30.0
        )
        if altitude < minimum_altitude:
            raise ValueError(
                f"海拔高度至少应为 {minimum_altitude:.1f} m，"
                + ("以高出悬停点地形30米" if stationary else "以高出整段航线最高地形30米")
            )
    return TargetConfig(
        model,
        speed,
        altitude,
        distance,
        direction,
        endpoint_xy=endpoint,
        azimuth_deg=azimuth_deg,
        pass_side=pass_side,
        pass_offset_m=pass_offset_m,
    )


def _finite_number(payload: dict, field: str, display: str) -> float:
    value = payload.get(field)
    if isinstance(value, bool):
        raise ValueError(f"{display}必须是有效数值")
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError(f"{display}必须是有效数值") from error
    if not math.isfinite(result):
        raise ValueError(f"{display}必须是有限数值")
    return result


def _group_path_points(config: TargetGroupConfig, lateral_offset: float) -> list[tuple[float, float]]:
    """生成地形净空检查点，横向偏移始终相对当前航迹切线。"""
    start_x, start_y = config.source_xy
    yaw = math.radians(90.0 - config.heading)
    if config.trajectory == "stationary":
        return [(
            start_x - math.sin(yaw) * lateral_offset,
            start_y + math.cos(yaw) * lateral_offset,
        )]
    if config.trajectory == "circle":
        turn = -1.0 if config.clockwise else 1.0
        center_x = start_x - turn * math.sin(yaw) * config.radius
        center_y = start_y + turn * math.cos(yaw) * config.radius
        start_angle = math.atan2(start_y - center_y, start_x - center_x)
        effective_radius = config.radius - turn * lateral_offset
        return [
            (
                center_x + effective_radius * math.cos(start_angle + turn * 2 * math.pi * index / 72),
                center_y + effective_radius * math.sin(start_angle + turn * 2 * math.pi * index / 72),
            )
            for index in range(73)
        ]

    end_x, end_y = config.endpoint_xy
    dx, dy = end_x - start_x, end_y - start_y
    length = math.hypot(dx, dy)
    tangent_x, tangent_y = dx / length, dy / length
    normal_x, normal_y = -tangent_y, tangent_x
    sample_count = max(2, math.ceil(length / 50.0))
    points = []
    for index in range(sample_count + 1):
        progress = length * index / sample_count
        wave = 0.0
        offset_normal_x, offset_normal_y = normal_x, normal_y
        if config.trajectory == "sine":
            wave = config.amplitude * math.sin(2.0 * math.pi * progress / config.wavelength)
            wave_slope = (
                config.amplitude
                * 2.0
                * math.pi
                / config.wavelength
                * math.cos(2.0 * math.pi * progress / config.wavelength)
            )
            derivative_x = tangent_x + normal_x * wave_slope
            derivative_y = tangent_y + normal_y * wave_slope
            derivative_length = math.hypot(derivative_x, derivative_y)
            offset_normal_x = -derivative_y / derivative_length
            offset_normal_y = derivative_x / derivative_length
        points.append((
            start_x + tangent_x * progress + normal_x * wave
            + offset_normal_x * lateral_offset,
            start_y + tangent_y * progress + normal_y * wave
            + offset_normal_y * lateral_offset,
        ))
    return points


def validate_group_config(
    payload: dict, terrain: TerrainMap, mavlink_system_id: int = 200,
) -> TargetGroupConfig:
    """校验 Gazebo GUI 的多靶机请求，并生成每架靶机的唯一运行配置。"""
    count_value = payload.get("count", 1)
    if isinstance(count_value, bool):
        raise ValueError("靶机数量必须是 1～4 的整数")
    try:
        count = int(count_value)
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError("靶机数量必须是 1～4 的整数") from error
    if count_value != count or not 1 <= count <= 4:
        raise ValueError("靶机数量必须是 1～4 的整数")
    if mavlink_system_id + count - 1 > 254:
        raise ValueError("靶机 MAVLink SYSID 范围超过 254")

    trajectory = str(payload.get("trajectory", "line"))
    trajectory = {"center_pass": "line", "straight": "line"}.get(
        trajectory, trajectory,
    )
    if trajectory not in {"line", "circle", "sine", "stationary"}:
        raise ValueError("轨迹类型必须选择直线飞行、圆形盘旋、正弦摆动或定点悬停")
    formation_enabled = payload.get("formation_enabled", count > 1)
    if not isinstance(formation_enabled, bool):
        raise ValueError("编队开关必须是布尔值")
    if count > 1 and not formation_enabled:
        raise ValueError("多架靶机必须启用编队，避免靶机在同一位置重叠")

    stationary = trajectory == "stationary"
    base = validate_config(
        payload, terrain, stationary=stationary, check_route=False,
    )
    lateral_spacing = _finite_number(
        payload, "lateral_spacing", "横向间距",
    ) if count > 1 else 0.0
    altitude_step = _finite_number(
        payload, "altitude_step", "相邻高度差",
    ) if count > 1 else 0.0
    if count > 1 and not 1.0 <= abs(lateral_spacing) <= 1000.0:
        raise ValueError("横向间距绝对值必须在 1～1000 米")
    if abs(altitude_step) > 1000.0:
        raise ValueError("相邻高度差绝对值不能超过 1000 米")

    radius = amplitude = wavelength = 0.0
    clockwise = payload.get("clockwise", True)
    if trajectory == "circle":
        radius = _finite_number(payload, "radius", "盘旋半径")
        if not 10.0 <= radius <= 5000.0:
            raise ValueError("盘旋半径必须在 10～5000 米")
        if not isinstance(clockwise, bool):
            raise ValueError("盘旋方向必须是布尔值")
        widest_offset = abs(lateral_spacing) * (count - 1)
        if widest_offset >= radius:
            raise ValueError("编队总横向偏移必须小于盘旋半径")
    elif trajectory == "sine":
        amplitude = _finite_number(payload, "amplitude", "正弦振幅")
        wavelength = _finite_number(payload, "wavelength", "正弦波长")
        if not 1.0 <= amplitude <= 2000.0:
            raise ValueError("正弦振幅必须在 1～2000 米")
        if not 20.0 <= wavelength <= 10000.0:
            raise ValueError("正弦波长必须在 20～10000 米")

    endpoint_xy = base.source_xy
    if trajectory in {"line", "sine"}:
        endpoint_xy = boundary_endpoint_xy(
            terrain,
            base.source_xy,
            base.heading,
            count=count,
            lateral_spacing=lateral_spacing,
            amplitude=amplitude if trajectory == "sine" else 0.0,
            wavelength=wavelength if trajectory == "sine" else 0.0,
        )

    group = TargetGroupConfig(
        model=base.model,
        trajectory=trajectory,
        count=count,
        speed=base.speed,
        altitude=base.altitude,
        distance=base.distance,
        direction=base.direction,
        radius=radius,
        clockwise=bool(clockwise),
        amplitude=amplitude,
        wavelength=wavelength,
        lateral_spacing=lateral_spacing,
        altitude_step=altitude_step,
        endpoint_xy=endpoint_xy,
        azimuth_deg=base.azimuth_deg,
        pass_side=base.pass_side,
        pass_offset_m=base.pass_offset_m,
    )
    members = []
    for index in range(count):
        lateral_offset = index * lateral_spacing
        altitude = base.altitude + index * altitude_step
        points = _group_path_points(group, lateral_offset)
        if stationary:
            maximum_height = terrain.maximum_route_height(points[0], points[0])
        else:
            maximum_height = max(
                terrain.maximum_route_height(first, second)
                for first, second in zip(points, points[1:])
            )
        minimum_altitude = terrain.origin_elevation + maximum_height + 30.0
        if altitude < minimum_altitude:
            raise ValueError(
                f"第 {index + 1} 架靶机海拔至少应为 {minimum_altitude:.1f} m，"
                + ("以高出悬停点地形30米" if stationary else "以高出整段航线最高地形30米")
            )
        source = points[0]
        entity_name = base.model if index == 0 else f"{base.model}_{index + 1}"
        members.append(replace(
            base,
            altitude=altitude,
            entity_name=entity_name,
            system_id=mavlink_system_id + index,
            source_xy_override=source,
            endpoint_xy=endpoint_xy,
        ))
    return replace(group, members=tuple(members))


def make_visual_model(source: Path, output: Path, model_name: str) -> Path:
    """生成无传感器、碰撞和控制插件的静态视觉模型运行副本。"""
    tree = ET.parse(source)
    root = tree.getroot()
    model = root.find("model")
    if model is None:
        raise ValueError(f"靶机 SDF 中没有顶层 model：{source}")
    model = copy.deepcopy(model)
    model.set("name", model_name)
    static = model.find("static")
    if static is None:
        static = ET.Element("static")
        model.insert(0, static)
    static.text = "true"
    pose = model.find("pose")
    if pose is not None:
        pose.text = "0 0 0 0 0 0"
    for parent in model.iter():
        for child in list(parent):
            if child.tag in {"sensor", "collision", "plugin"}:
                parent.remove(child)

    output.parent.mkdir(parents=True, exist_ok=True)
    result = ET.Element("sdf", version=root.get("version", "1.9"))
    result.append(model)
    ET.indent(result, space="  ")
    ET.ElementTree(result).write(output, encoding="utf-8", xml_declaration=True)
    return output


def mavlink2_frame(
    message_id: int,
    payload: bytes,
    crc_extra: int,
    sequence: int,
    system_id: int,
    component_id: int = 1,
) -> bytes:
    """打包一个不签名的 MAVLink 2 数据帧，不依赖 pymavlink。"""
    if not 0 <= message_id <= 0xFFFFFF:
        raise ValueError("MAVLink message_id 超出范围")
    if len(payload) > 255:
        raise ValueError("MAVLink payload 过长")
    header = bytes(
        (
            len(payload),
            0,
            0,
            sequence & 0xFF,
            system_id,
            component_id,
            message_id & 0xFF,
            (message_id >> 8) & 0xFF,
            (message_id >> 16) & 0xFF,
        )
    )
    checksum = 0xFFFF
    for value in header + payload + bytes((crc_extra,)):
        temporary = value ^ (checksum & 0xFF)
        temporary = (temporary ^ (temporary << 4)) & 0xFF
        checksum = (
            (checksum >> 8)
            ^ (temporary << 8)
            ^ (temporary << 3)
            ^ (temporary >> 4)
        ) & 0xFFFF
    return b"\xfd" + header + payload + struct.pack("<H", checksum)


class MavlinkTargetProxy:
    """向 QGC 单向广播轻量靶机状态；不监听或响应任何控制指令。"""

    def __init__(self, address: tuple[str, int], system_id: int):
        if not 1 <= system_id <= 254:
            raise ValueError("靶机 MAVLink SYSID 必须在 1～254 范围内")
        self.address = address
        self.system_id = system_id
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sequence = 0
        self.started_at = time.monotonic()
        self.last_heartbeat = -math.inf
        self.last_position = -math.inf
        self.last_gps = -math.inf

    def _send(self, message_id: int, payload: bytes, crc_extra: int) -> None:
        frame = mavlink2_frame(
            message_id,
            payload,
            crc_extra,
            self.sequence,
            self.system_id,
        )
        self.sequence = (self.sequence + 1) & 0xFF
        self.socket.sendto(frame, self.address)

    def update(
        self,
        config: TargetConfig,
        truth: tuple[float, float, float, float, bool],
        latitude: float,
        longitude: float,
        origin_elevation: float,
        heading_deg: float | None = None,
    ) -> None:
        now = time.monotonic()
        _x, _y, _z, speed, done = truth
        if now - self.last_heartbeat >= 1.0:
            # 固定翼、通用飞控、已解锁、活动状态。使用 GENERIC 避免 QGC
            # 将此轻量代理误判为版本不受支持的 PX4 飞控。
            heartbeat = struct.pack("<IBBBBB", 0, 1, 0, 129, 4, 3)
            self._send(0, heartbeat, 50)
            self.last_heartbeat = now

        actual_heading = config.heading if heading_deg is None else heading_deg % 360.0
        heading = int(round(actual_heading * 100)) % 36000
        heading_rad = math.radians(actual_heading)
        unit_east, unit_north = math.sin(heading_rad), math.cos(heading_rad)
        velocity = 0.0 if done else speed
        velocity_east = unit_east * velocity
        velocity_north = unit_north * velocity
        boot_ms = int((now - self.started_at) * 1000) & 0xFFFFFFFF
        altitude_mm = int(round(config.altitude * 1000))
        relative_altitude_mm = int(round((config.altitude - origin_elevation) * 1000))

        if now - self.last_position >= 0.2:
            # QGC 地图机头读取姿态 yaw，不读取 GLOBAL_POSITION_INT.hdg。
            # MAVLink 使用北为零、顺时针为正的 NED yaw，与 Gazebo ENU yaw 不同。
            yaw_ned = math.radians((actual_heading + 180.0) % 360.0 - 180.0)
            attitude = struct.pack(
                "<Iffffff", boot_ms, 0.0, 0.0, yaw_ned, 0.0, 0.0, 0.0,
            )
            self._send(30, attitude, 39)
            global_position = struct.pack(
                "<IiiiihhhH",
                boot_ms,
                int(round(latitude * 1e7)),
                int(round(longitude * 1e7)),
                altitude_mm,
                relative_altitude_mm,
                int(round(velocity_north * 100)),
                int(round(velocity_east * 100)),
                0,
                heading,
            )
            self._send(33, global_position, 104)
            vfr_hud = struct.pack(
                "<ffffhH",
                float(velocity),
                float(velocity),
                float(config.altitude),
                0.0,
                heading // 100,
                0,
            )
            self._send(74, vfr_hud, 20)
            self.last_position = now

        if now - self.last_gps >= 1.0:
            gps_raw = struct.pack(
                "<QiiiHHHHBB",
                int(time.time() * 1_000_000),
                int(round(latitude * 1e7)),
                int(round(longitude * 1e7)),
                altitude_mm,
                100,
                150,
                int(round(velocity * 100)),
                heading,
                3,
                12,
            )
            self._send(24, gps_raw, 24)
            self.last_gps = now

    def close(self) -> None:
        self.socket.close()


class TargetSession:
    def __init__(self, manager: "TargetManager", config: TargetConfig):
        self.manager = manager
        self.config = config
        self.stop_event = threading.Event()
        self.collided_event = threading.Event()
        self.crashed_event = threading.Event()
        self.truth_event = threading.Event()
        self.truth_lock = threading.Lock()
        self.truth: tuple[float, float, float, float, bool] | None = None
        self.dynamic_heading: float | None = None
        self.mavlink_proxy = MavlinkTargetProxy(
            manager.qgc_address, config.system_id or manager.mavlink_system_id
        )
        self.mavlink_failed = False
        self.model_created = False
        self.cleaned = False
        self.destroyed = False
        self.crash_deadline: float | None = None
        self.state = "starting"
        self.status_callback = None

    def _status(self, state: str, message: str) -> None:
        with self.manager.lock:
            if state in ("starting", "running") and (
                self.stop_event.is_set() or self.collided_event.is_set()
            ):
                return
            self.state = state
            if self.status_callback is not None:
                self.status_callback(self, state, message)
                return
            if state == "error":
                self.manager.publish_status(state, message, self.config.model_name, error=message)
            else:
                self.manager.publish_status(state, message, self.config.model_name)

    def _run_gz_service(self, service: str, request_type: str, request: str) -> bool:
        command = [
            "gz", "service", "-s", service,
            "--reqtype", request_type,
            "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000",
            "--req", request,
        ]
        result = subprocess.run(command, capture_output=True, text=True, timeout=8)
        return result.returncode == 0 and "data: true" in result.stdout

    def create_model(self) -> None:
        source = (
            self.manager.assets_root
            / "models" / "vehicles" / self.config.model / "model.sdf"
        )
        output = (
            self.manager.runtime_dir / "target" / f"{self.config.model_name}_visual.sdf"
        )
        make_visual_model(source, output, self.config.model_name)
        x, y = self.config.source_xy
        z = self.config.altitude - self.manager.terrain.origin_elevation
        yaw = self.config.yaw
        request = (
            f'sdf_filename: "{output}" '
            f'name: "{self.config.model_name}" allow_renaming: false '
            f'pose: {{position: {{x: {x:.9f}, y: {y:.9f}, z: {z:.9f}}}, '
            f'orientation: {{z: {math.sin(yaw / 2):.12f}, w: {math.cos(yaw / 2):.12f}}}}}'
        )
        if not self._run_gz_service(
            f"/world/{self.manager.world}/create", "gz.msgs.EntityFactory", request
        ):
            raise RuntimeError("Gazebo 未能生成靶机视觉模型")
        self.model_created = True

    def remove_model(self) -> None:
        if not self.model_created:
            return
        if not self._run_gz_service(
            f"/world/{self.manager.world}/remove",
            "gz.msgs.Entity",
            f'name: "{self.config.model_name}" type: MODEL',
        ):
            raise RuntimeError("Gazebo 未能移除靶机视觉模型")
        self.model_created = False

    def trajectory_command(self) -> str:
        start_x, start_y = self.config.source_xy
        z = self.config.altitude - self.manager.terrain.origin_elevation
        yaw = self.config.yaw
        end_x, end_y = self.config.endpoint_xy
        return (
            f"START {self.config.model_name} {start_x:.12g} {start_y:.12g} "
            f"{z:.12g} {end_x:.12g} {end_y:.12g} "
            f"{self.config.speed:.12g} {yaw:.12g}"
        )

    def on_truth(
        self, model: str, x: float, y: float, z: float, speed: float, done: bool,
        yaw: float | None = None,
    ) -> None:
        if model != self.config.model_name:
            return
        with self.truth_lock:
            self.truth = (x, y, z, speed, done)
            if yaw is not None:
                self.dynamic_heading = (90.0 - math.degrees(yaw)) % 360.0
        self.truth_event.set()

    def current_kinematics(self) -> tuple[float, float, float, float, float]:
        with self.truth_lock:
            truth = self.truth
            heading = self.dynamic_heading
        if truth is not None:
            x, y, z, speed, done = truth
            actual_speed = 0.0 if done else speed
        else:
            x, y = self.config.source_xy
            origin = getattr(getattr(self.manager, "terrain", None), "origin_elevation", 0.0)
            z = self.config.altitude - float(origin)
            actual_speed = self.config.speed
        actual_heading = self.config.heading if heading is None else heading
        heading_rad = math.radians(actual_heading)
        vx = math.sin(heading_rad) * actual_speed
        vy = math.cos(heading_rad) * actual_speed
        return x, y, z, vx, vy

    def crash_ground_z(self) -> tuple[float, float]:
        x, y, z, vx, vy = self.current_kinematics()
        terrain = getattr(self.manager, "terrain", None)
        ground_z = predict_crash_ground_z(terrain, x, y, z, vx, vy)
        fall_height = max(0.0, z - ground_z)
        timeout = max(15.0, math.sqrt(2.0 * fall_height / CRASH_GRAVITY_M_S2) * 4.0)
        return ground_z, timeout

    def on_collision(self, relative_speed: float) -> None:
        if self.collided_event.is_set() or self.stop_event.is_set():
            return
        self.collided_event.set()
        ground_z, timeout = self.crash_ground_z()
        self.crash_deadline = time.monotonic() + timeout
        self.manager.publish_trajectory(
            f"CRASH {self.config.model_name} {ground_z:.6f}"
        )
        self._status(
            "collided",
            f"靶机已与 PX4 飞机碰撞（相对速度 {relative_speed:.1f} m/s），"
            "QGC 状态已停止，正在失控坠毁…",
        )

    def on_crashed(self, model: str) -> None:
        if model == self.config.model_name and self.collided_event.is_set():
            self.crashed_event.set()

    def _send_mavlink(self) -> None:
        with self.truth_lock:
            truth = self.truth
        if truth is None:
            return
        x, y, _z, _speed, _done = truth
        latitude, longitude = coordinate_offset(
            self.manager.terrain.center_latitude,
            self.manager.terrain.center_longitude,
            x,
            y,
        )
        try:
            self.mavlink_proxy.update(
                self.config,
                truth,
                latitude,
                longitude,
                self.manager.terrain.origin_elevation,
                self.dynamic_heading,
            )
        except (OSError, ValueError, OverflowError, struct.error) as error:
            if not self.mavlink_failed:
                self.mavlink_failed = True
                self._status(
                    "running",
                    f"靶机仍在运行，但 QGC 状态发送失败：{error}；"
                    "将继续重试",
                )
            return
        if self.mavlink_failed:
            self.mavlink_failed = False
            self._status("running", "QGC 状态发送已恢复，靶机继续运行")

    def run(self) -> None:
        if self.stop_event.is_set():
            return
        self._status("starting", "正在生成靶机视觉模型…")
        self.create_model()
        if self.stop_event.is_set():
            return
        command = self.trajectory_command()
        deadline = time.monotonic() + 10.0
        while (time.monotonic() < deadline and not self.stop_event.is_set()
               and not self.collided_event.is_set()):
            with self.manager.lock:
                if self.stop_event.is_set() or self.collided_event.is_set():
                    break
                self.manager.publish_trajectory(command)
            if self.truth_event.wait(0.2):
                break
        else:
            if self.stop_event.is_set():
                return
            if not self.collided_event.is_set():
                raise RuntimeError("场景航迹插件未返回靶机位置")

        if not self.stop_event.is_set() and not self.collided_event.is_set():
            self._status(
                "running",
                f"{MODEL_RULES[self.config.model]['display']}正以 "
                f"{self.config.speed:g} m/s 沿直线飞向场景边界",
            )
        endpoint_reported = False
        while not self.stop_event.wait(0.05):
            with self.manager.lock:
                if self.stop_event.is_set():
                    break
                if self.collided_event.is_set():
                    if self.crashed_event.is_set() or (
                        self.crash_deadline is not None
                        and time.monotonic() >= self.crash_deadline
                    ):
                        self.destroyed = True
                        break
                    continue
                self._send_mavlink()
            with self.truth_lock:
                done = self.truth is not None and self.truth[4]
            if done and not endpoint_reported:
                self._status("running", "靶机已到达场景边界，正在终点等待")
                endpoint_reported = True

    def cleanup(self) -> None:
        if self.cleaned:
            return
        self.stop_event.set()
        command = "STOP" if not self.config.entity_name else f"STOP {self.config.model_name}"
        self.manager.publish_trajectory(command)
        self.mavlink_proxy.close()
        self.remove_model()
        self.cleaned = True


class TargetGroupSession:
    """以同一仿真时钟启动和维护一组编队靶机。"""

    def __init__(self, manager: "TargetManager", config: TargetGroupConfig):
        self.manager = manager
        self.config = config
        self.stop_event = threading.Event()
        self.state = "starting"
        self.all_destroyed = False
        self.sessions: list[TargetSession] = []
        try:
            self.sessions = [TargetSession(manager, member) for member in config.members]
            for session in self.sessions:
                session.status_callback = self._member_status
        except Exception:
            for session in self.sessions:
                session.mavlink_proxy.close()
            raise

    def _target_status(self) -> list[dict]:
        return [
            {
                "target_id": index + 1,
                "entity_name": session.config.model_name,
                "state": session.state,
            }
            for index, session in enumerate(self.sessions)
        ]

    def _active_target_models(self) -> list[str]:
        return [
            session.config.model_name
            for session in self.sessions
            if session.state != "destroyed"
        ]

    def _status(self, state: str, message: str, *, error: str | None = None) -> None:
        self.state = state
        if state == "error" and error is None:
            error = message
        self.manager.publish_status(
            state,
            message,
            self.config.model,
            error=error,
            target_models=self._active_target_models(),
            targets=self._target_status(),
        )

    def _member_status(
        self, session: TargetSession, state: str, message: str,
    ) -> None:
        group_state = self.state if self.state in {"starting", "stopping"} else "running"
        self._status(group_state, f"{session.config.model_name}：{message}")

    def trajectory_command(self) -> str:
        start_x, start_y = self.config.source_xy
        end_x, end_y = self.config.endpoint_xy
        z = self.config.altitude - self.manager.terrain.origin_elevation
        yaw = math.radians(90.0 - self.config.heading)
        shape1 = shape2 = 0.0
        if self.config.trajectory == "circle":
            shape1 = self.config.radius
            shape2 = -1.0 if self.config.clockwise else 1.0
        elif self.config.trajectory == "sine":
            shape1 = self.config.amplitude
            shape2 = self.config.wavelength
        models = " ".join(session.config.model_name for session in self.sessions)
        return (
            f"START_GROUP {self.config.trajectory} {self.config.count} "
            f"{start_x:.12g} {start_y:.12g} {z:.12g} "
            f"{end_x:.12g} {end_y:.12g} {self.config.speed:.12g} {yaw:.12g} "
            f"{shape1:.12g} {shape2:.12g} {self.config.lateral_spacing:.12g} "
            f"{self.config.altitude_step:.12g} {models}"
        )

    def on_truth(
        self, model: str, x: float, y: float, z: float, speed: float, done: bool,
        yaw: float | None = None,
    ) -> None:
        for session in self.sessions:
            if session.config.model_name == model:
                session.on_truth(model, x, y, z, speed, done, yaw)
                return

    def on_collision(self, model: str, relative_speed: float) -> None:
        for session in self.sessions:
            if session.config.model_name != model:
                continue
            if session.collided_event.is_set() or self.stop_event.is_set():
                return
            session.collided_event.set()
            session.state = "crashing"
            ground_z, timeout = session.crash_ground_z()
            session.crash_deadline = time.monotonic() + timeout
            self.manager.publish_trajectory(f"CRASH {model} {ground_z:.6f}")
            active = [item for item in self.sessions if not item.collided_event.is_set()]
            state = "running" if active else "collided"
            self._status(
                state,
                f"{model} 已与 PX4 飞机碰撞（相对速度 {relative_speed:.1f} m/s），"
                "QGC 状态已停止，正在失控坠毁…",
            )
            return

    def on_crashed(self, model: str) -> None:
        for session in self.sessions:
            if session.config.model_name == model and session.collided_event.is_set():
                session.crashed_event.set()
                return

    def _cleanup_crashed_members(self) -> bool:
        now = time.monotonic()
        ready: list[TargetSession] = []
        with self.manager.lock:
            for session in self.sessions:
                if not session.collided_event.is_set() or session.cleaned:
                    continue
                if session.crashed_event.is_set() or (
                    session.crash_deadline is not None and now >= session.crash_deadline
                ):
                    ready.append(session)
        if not ready:
            return False

        destroyed_names: list[str] = []
        for session in ready:
            self.manager.publish_trajectory(f"STOP {session.config.model_name}")
            session.mavlink_proxy.close()
            session.remove_model()
            with self.manager.lock:
                session.cleaned = True
                session.state = "destroyed"
            destroyed_names.append(session.config.model_name)

        with self.manager.lock:
            remaining = [item for item in self.sessions if item.state != "destroyed"]
            if not remaining:
                self.all_destroyed = True
                return True
            if self.stop_event.is_set():
                return False
            survivors = [item for item in remaining if not item.collided_event.is_set()]
            next_state = "running" if survivors else "collided"
            self._status(next_state, f"{'、'.join(destroyed_names)} 已触地坠毁并移除")
            return False

    def run(self) -> None:
        if self.stop_event.is_set():
            return
        self._status("starting", f"正在生成 {self.config.count} 架靶机视觉模型…")
        for session in self.sessions:
            if self.stop_event.is_set():
                return
            session.create_model()
        command = self.trajectory_command()
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and not self.stop_event.is_set():
            self.manager.publish_trajectory(command)
            if all(session.truth_event.wait(0.02) for session in self.sessions):
                break
            self.stop_event.wait(0.1)
        else:
            if not self.stop_event.is_set():
                missing = [
                    session.config.model_name for session in self.sessions
                    if not session.truth_event.is_set()
                ]
                raise RuntimeError(
                    "场景航迹插件未返回靶机位置：" + "、".join(missing)
                )
            return

        for session in self.sessions:
            if not session.collided_event.is_set():
                session.state = "running"
        self._status(
            "running",
            f"{self.config.count} 架{MODEL_RULES[self.config.model]['display']}"
            + ("正在定点悬停" if self.config.trajectory == "stationary"
               else f"正在按{self.config.trajectory}轨迹飞行"),
        )
        endpoint_reported = False
        while not self.stop_event.wait(0.05):
            if self._cleanup_crashed_members():
                return
            for session in self.sessions:
                if not session.collided_event.is_set():
                    session._send_mavlink()
            if self.config.trajectory in {"line", "sine"} and not endpoint_reported:
                active_sessions = [
                    session for session in self.sessions
                    if not session.collided_event.is_set()
                ]
                with_truth = bool(active_sessions) and all(
                    session.truth is not None for session in active_sessions
                )
                if with_truth and all(session.truth[4] for session in active_sessions):
                    self._status("running", "编队已到达场景边界，正在原位等待")
                    endpoint_reported = True

    def cleanup(self) -> None:
        self.stop_event.set()
        self.manager.publish_trajectory("STOP_ALL")
        errors = []
        for session in self.sessions:
            if not session.cleaned:
                try:
                    session.mavlink_proxy.close()
                    session.remove_model()
                    session.cleaned = True
                except Exception as error:
                    errors.append(f"{session.config.model_name}：{error}")
        if errors:
            raise RuntimeError("；".join(errors))


class TargetManager:
    def __init__(self, args):
        from gz.msgs10.stringmsg_pb2 import StringMsg
        from gz.transport13 import Node

        self.StringMsg = StringMsg
        self.world = args.world
        self.runtime_dir = args.runtime_dir.resolve()
        self.assets_root = args.assets_root.resolve()
        self.qgc_address = parse_station(args.qgc_address)
        self.mavlink_system_id = args.mavlink_system_id
        if not 1 <= self.mavlink_system_id <= 251:
            raise ValueError("靶机 MAVLink 起始 SYSID 必须在 1～251 范围内")
        world_dir = self.assets_root / "worlds" / self.world
        self.terrain = TerrainMap(world_dir / "metadata.json", world_dir / "assets")
        # transport 回调可能在订阅成功后立即到达，先准备所有共享状态。
        self.lock = threading.RLock()
        self.session: TargetSession | TargetGroupSession | None = None
        self.pending_config: TargetConfig | TargetGroupConfig | None = None
        self.worker: threading.Thread | None = None
        self.shutdown_event = threading.Event()
        self.node = Node()
        self.status_publisher = self.node.advertise(STATUS_TOPIC, StringMsg)
        self.trajectory_publisher = self.node.advertise(
            TRAJECTORY_COMMAND_TOPIC, StringMsg
        )
        if not self.node.subscribe(StringMsg, COMMAND_TOPIC, self.on_command):
            raise RuntimeError(f"无法订阅靶机命令话题：{COMMAND_TOPIC}")
        if not self.node.subscribe(
            StringMsg, TRAJECTORY_STATUS_TOPIC, self.on_trajectory_status
        ):
            raise RuntimeError(f"无法订阅航迹状态话题：{TRAJECTORY_STATUS_TOPIC}")
        if not self.node.subscribe(
            StringMsg, COLLISION_EVENT_TOPIC, self.on_collision_event
        ):
            raise RuntimeError(f"无法订阅碰撞事件话题：{COLLISION_EVENT_TOPIC}")

    def _message(self, value: str):
        message = self.StringMsg()
        message.data = value
        return message

    def publish_trajectory(self, value: str) -> None:
        self.trajectory_publisher.publish(self._message(value))

    def publish_status(
        self, state: str, message: str, model: str | None = None,
        *, error: str | None = None,
        target_models: list[str] | None = None,
        targets: list[dict] | None = None,
    ) -> None:
        payload = {"state": state, "message": message}
        if model:
            payload["model"] = model
        if error:
            payload["error"] = error
        if target_models is not None:
            payload["target_models"] = target_models
        if targets is not None:
            payload["targets"] = targets
        value = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.status_publisher.publish(self._message(value))
        print(value, flush=True)

    def reject_command(self, message: str) -> None:
        """拒绝请求时保留当前会话状态，避免 GUI 将仍在飞行的靶机隐藏。"""
        with self.lock:
            session = self.session
            state = session.state if session is not None else "error"
            model = session.config.model if session is not None else None
            if isinstance(session, TargetGroupSession):
                self.publish_status(
                    state,
                    message,
                    model,
                    error=message,
                    target_models=session._active_target_models(),
                    targets=session._target_status(),
                )
            else:
                self.publish_status(state, message, model, error=message)

    def on_trajectory_status(self, message) -> None:
        fields = message.data.split()
        if len(fields) == 5 and fields[0] == "CRASHED":
            try:
                model = fields[1]
                coords = tuple(map(float, fields[2:5]))
                if not all(math.isfinite(value) for value in coords):
                    return
            except (ValueError, TypeError):
                return
            with self.lock:
                session = self.session
                if session is not None and hasattr(session, "on_crashed"):
                    session.on_crashed(model)
            return
        if len(fields) not in (7, 8) or fields[0] != "POSE":
            return
        try:
            model = fields[1]
            x, y, z, speed = map(float, fields[2:6])
            done = bool(int(fields[6]))
            yaw = float(fields[7]) if len(fields) == 8 else None
        except (ValueError, TypeError):
            return
        with self.lock:
            session = self.session
            if session is not None:
                session.on_truth(model, x, y, z, speed, done, yaw)

    def on_command(self, message) -> None:
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                raise ValueError("命令必须是 JSON 对象")
            command = payload.get("command")
            if command == "start":
                self.start(payload)
            elif command == "stop":
                self.stop()
            else:
                raise ValueError("未知靶机命令")
        except (json.JSONDecodeError, ValueError) as error:
            self.reject_command(str(error))

    def on_collision_event(self, message) -> None:
        try:
            payload = json.loads(message.data)
            if not isinstance(payload, dict):
                return
            if payload.get("collision_type") != "px4_target":
                return
            relative_speed = float(payload["relative_speed_m_s"])
            target_model = str(payload.get("entity_2", ""))
            if not math.isfinite(relative_speed) or relative_speed < 0:
                return
        except (json.JSONDecodeError, KeyError, TypeError, ValueError):
            return
        with self.lock:
            session = self.session
            if isinstance(session, TargetGroupSession):
                session.on_collision(target_model, relative_speed)
            elif session is not None and target_model == session.config.model_name:
                session.on_collision(relative_speed)

    def _ensure_worker(self) -> None:
        """由持有 lock 的调用者启动唯一的会话工作线程。"""
        if self.worker is None:
            self.worker = threading.Thread(target=self._run_sessions, daemon=True)
            self.worker.start()

    def start(self, payload: dict) -> None:
        with self.lock:
            if self.shutdown_event.is_set():
                self.reject_command("靶机管理服务正在退出")
                return
            if self.session is not None or self.pending_config is not None:
                self.reject_command("靶机正在运行，请先终止靶机")
                return
            group_request = any(
                field in payload
                for field in ("count", "trajectory", "formation_enabled")
            )
            try:
                config = (
                    validate_group_config(
                        payload, self.terrain, self.mavlink_system_id,
                    )
                    if group_request
                    else validate_config(payload, self.terrain)
                )
            except ValueError as error:
                self.reject_command(str(error))
                return
            self.pending_config = config
            self._ensure_worker()

    def _run_sessions(self) -> None:
        while True:
            with self.lock:
                if self.shutdown_event.is_set():
                    self.pending_config = None
                if self.session is None:
                    config = self.pending_config
                    self.pending_config = None
                    if config is None:
                        self.worker = None
                        return
                    try:
                        self.session = (
                            TargetGroupSession(self, config)
                            if isinstance(config, TargetGroupConfig)
                            else TargetSession(self, config)
                        )
                    except Exception as error:
                        self.worker = None
                        self.publish_status("error", f"无法创建靶机会话：{error}")
                        return
                session = self.session
            error = None
            try:
                session.run()
            except Exception as caught:
                if session.stop_event.is_set():
                    print(f"靶机启动过程已按请求终止：{caught}", flush=True)
                else:
                    error = caught
                    print(f"靶机运行失败：{caught}", flush=True)
            try:
                session.cleanup()
            except Exception as caught:
                # 保留旧会话以便 stop 重试清理，禁止生成同名或第二个模型。
                with self.lock:
                    self.pending_config = None
                    self.worker = None
                    session._status("error", f"靶机清理失败，未启动新靶机：{caught}")
                return
            with self.lock:
                self.session = None
                if self.shutdown_event.is_set():
                    self.pending_config = None
                if self.pending_config is not None:
                    continue
                self.worker = None
                if not self.shutdown_event.is_set():
                    if error is not None:
                        self.publish_status("error", f"靶机启动或航迹控制失败：{error}")
                    elif getattr(session, "destroyed", False) or getattr(
                        session, "all_destroyed", False
                    ):
                        self.publish_status("idle", "靶机已坠毁，模型、航迹和 QGC 状态已清理")
                    else:
                        self.publish_status("idle", "靶机已终止，航迹和 QGC 状态已停止")
                return

    def stop(self) -> None:
        with self.lock:
            self.pending_config = None
            session = self.session
            if session is None:
                self.publish_status("idle", "当前没有运行中的靶机")
                return
            session.stop_event.set()
            session._status("stopping", "正在终止靶机并停止航迹与 QGC 状态…")
            self._ensure_worker()

    def shutdown(self) -> None:
        self.shutdown_event.set()
        with self.lock:
            self.pending_config = None
            session = self.session
            if session:
                session.stop_event.set()
                self._ensure_worker()
            worker = self.worker
        if worker and worker is not threading.current_thread():
            worker.join(timeout=20)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", required=True)
    parser.add_argument("--runtime-dir", type=Path, required=True)
    parser.add_argument("--assets-root", type=Path, required=True)
    parser.add_argument("--qgc-address", default="127.0.0.1:14550")
    parser.add_argument("--mavlink-system-id", type=int, default=200)
    args = parser.parse_args()
    manager = TargetManager(args)

    def request_shutdown(_signum, _frame):
        manager.shutdown_event.set()

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    print(
        f"靶机管理服务已就绪：command={COMMAND_TOPIC} status={STATUS_TOPIC} "
        f"mode=scene-trajectory qgc={args.qgc_address} "
        f"sysid={args.mavlink_system_id}",
        flush=True,
    )
    manager.publish_status("idle", "等待启动靶机")
    try:
        while not manager.shutdown_event.wait(0.2):
            pass
    finally:
        manager.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
