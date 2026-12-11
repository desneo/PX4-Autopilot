"""单机 PX4 SITL UDP/HIL 适配；控制包是采样输出，不是控制器逐步完成 ACK。"""
from __future__ import annotations

from dataclasses import dataclass
import math
import random
import socket
from typing import Mapping

try:
    from .environment import (EnvBus, NavInit, add, cross, finite, inverse_rotate,
                              ned_to_geodetic, quaternion, rotate, vector)
    from .model import IDX_ACCB, IDX_P_B, IDX_P_DOT, IDX_Q, IDX_U_B, IDX_X_N
except ImportError:
    from environment import (EnvBus, NavInit, add, cross, finite, inverse_rotate,
                             ned_to_geodetic, quaternion, rotate, vector)
    from model import IDX_ACCB, IDX_P_B, IDX_P_DOT, IDX_Q, IDX_U_B, IDX_X_N


# 前提：本次 runtime 的 PWM_MAIN_FUNC1..4=101..104，非可逆电机。
# PX4 motor1 FR/2 BL/3 FL/4 BR -> CJ prop1 FR/2 BR/3 BL/4 FL。
# 来源：rocket airframe CA_ROTOR*；PWMSim.cpp 的 [0,1] 归一化。
# 此静态映射尚不能代替真实闭环逐通道方向验收。
CJ_CONTROL_INDICES = (0, 3, 1, 2)
STANDARD_GRAVITY = 9.80665
SENSOR_UPDATED = 0x1BFF  # accel/gyro/mag/abs_pressure/pressure_alt/temperature；不发布airspeed。


class HilError(RuntimeError):
    pass


_MAVLINK_COMMON = None


def mavlink_dialect():
    # 明确使用 MAVLink2 common；不能依赖 mavutil 的全局 MAVLINK20 环境变量。
    global _MAVLINK_COMMON
    if _MAVLINK_COMMON is not None:
        return _MAVLINK_COMMON
    try:
        from pymavlink.dialects.v20 import common
    except ImportError as error:
        raise HilError('正式 CJ HIL 需要已安装的 pymavlink；不会自动下载或回退') from error
    _MAVLINK_COMMON = common
    return common


def _wire_integer(value: float, scale: float, low: int, high: int, name: str) -> int:
    result = round(finite(value, name)*scale)
    if not low <= result <= high:
        raise HilError(f'{name} 超出 MAVLink 字段范围')
    return result


@dataclass(frozen=True)
class RigidBodyState:
    """CJ CG 真值：局部NED位置，FRD->NED姿态；v/a/omega/alpha均为FRD。

    acceleration_body_mps2 是惯性加速度分量，包含重力造成的运动，尚非IMU比力。
    """
    position_ned_m: tuple[float, float, float]
    quaternion_wxyz: tuple[float, float, float, float]
    velocity_body_mps: tuple[float, float, float]
    acceleration_body_mps2: tuple[float, float, float]
    angular_velocity_body_rps: tuple[float, float, float]
    angular_acceleration_body_rps2: tuple[float, float, float]

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            object.__setattr__(self, name, quaternion(getattr(self, name)) if name == 'quaternion_wxyz'
                               else vector(getattr(self, name), name=name))

    @classmethod
    def from_output(cls, output: Mapping[str, float]) -> RigidBodyState:
        """消费生产 Plant 的75项flat dict；数组下标沿用生成头的1起始展平键。"""
        def values(*names):
            return tuple(output['state.'+name] for name in names)
        return cls(values('x_n_m', 'y_n_m', 'z_n_m'),
                   values(*(f'q[{i}]' for i in range(1, 5))),
                   values('u_b_mps', 'v_b_mps', 'w_b_mps'),
                   values(*(f'Accb_mps2[{i}]' for i in range(1, 4))),
                   values('p_b_rps', 'q_b_rps', 'r_b_rps'),
                   values('p_b_dot', 'q_b_dot', 'r_b_dot'))

    @classmethod
    def from_nav_init(cls, initial: NavInit) -> RigidBodyState:
        # 启动静态快照；首个真实CJ输出到达后必须替换，不能继续用零加速度冒充飞行状态。
        return cls(initial.position_ned_m, initial.quaternion_wxyz, initial.velocity_body_mps,
                   (0, 0, 0), initial.angular_velocity_body_rps, (0, 0, 0))


@dataclass(frozen=True)
class SensorExtrinsics:
    """传感器相对CJ CG的FRD杆臂；HIL数据已经统一到PX4机体FRD轴。"""
    imu_offset_body_m: tuple[float, float, float] = (0, 0, 0)
    gps_offset_body_m: tuple[float, float, float] = (0, 0, 0)

    def __post_init__(self):
        for name in self.__dataclass_fields__:
            object.__setattr__(self, name, vector(getattr(self, name), name=name))

    @classmethod
    def from_model_flu(cls, cg_flu, imu_flu, gps_flu) -> SensorExtrinsics:
        cg, imu, gps = vector(cg_flu), vector(imu_flu), vector(gps_flu)
        def offset(point):
            delta = tuple(point[i]-cg[i] for i in range(3))
            return delta[0], -delta[1], -delta[2]
        return cls(offset(imu), offset(gps))


class HilSynthesizer:
    def __init__(self, nav: NavInit, magnetic_ned_gauss,
                 extrinsics: SensorExtrinsics | None = None,
                 gps_eph_m: float = 0.5, gps_epv_m: float = 0.8,
                 satellites_visible: int = 12, baro_noise_stddev_pa: float = 0,
                 noise_seed: int = 0, mag_noise_stddev_gauss: float = 0):
        self.nav = nav
        self.magnetic_ned_gauss = vector(magnetic_ned_gauss, name='NED磁场Gauss')
        if math.hypot(*self.magnetic_ned_gauss) <= 0:
            raise ValueError('磁场大小必须为正')
        self.extrinsics = extrinsics or SensorExtrinsics()
        self.eph = _wire_integer(gps_eph_m, 100, 0, 65534, 'GPS EPH')
        self.epv = _wire_integer(gps_epv_m, 100, 0, 65534, 'GPS EPV')
        if not isinstance(satellites_visible, int) or not 4 <= satellites_visible <= 254:
            raise ValueError('可见卫星数必须在4..254')
        self.satellites_visible = satellites_visible
        self.baro_noise_stddev_pa = finite(baro_noise_stddev_pa, '气压测量噪声标准差Pa')
        if self.baro_noise_stddev_pa < 0:
            raise ValueError('气压测量噪声标准差不能为负')
        if not isinstance(noise_seed, int):
            raise ValueError('气压测量噪声种子必须为整数')
        self.noise_seed = noise_seed
        # 局部随机源不共享全局状态；噪声只作用于传感器，不写回动力学环境。
        self._baro_random = random.Random(noise_seed)
        self.mag_noise_stddev_gauss = finite(mag_noise_stddev_gauss, '磁场测量噪声标准差Gauss')
        if self.mag_noise_stddev_gauss < 0:
            raise ValueError('磁场测量噪声标准差不能为负')
        # 不同传感器使用独立随机流；开关气压噪声不改变磁场噪声序列。
        self.mag_noise_seed = noise_seed ^ 0x4D4147
        self._mag_random = random.Random(self.mag_noise_seed)

    def sensor(self, time_usec: int, state: RigidBodyState, env: EnvBus):
        m = mavlink_dialect()
        q, omega = state.quaternion_wxyz, state.angular_velocity_body_rps
        r = self.extrinsics.imu_offset_body_m
        acceleration = add(state.acceleration_body_mps2,
                           cross(state.angular_acceleration_body_rps2, r),
                           cross(omega, cross(omega, r)))
        gravity_body = inverse_rotate(q, env.gravity_ned_mps2)
        specific_force = tuple(acceleration[i]-gravity_body[i] for i in range(3))
        magnetic = inverse_rotate(q, self.magnetic_ned_gauss)
        if self.mag_noise_stddev_gauss:
            # 继承当前GZ8有效测量幅度：原插件field_tesla在本版本实为Gauss，
            # 此处std直接以Gauss使用；世界磁场真值的Tesla->Gauss转换仍由调用方完成。
            magnetic = tuple(value+self._mag_random.gauss(0.0, self.mag_noise_stddev_gauss)
                             for value in magnetic)
        if not all(math.isfinite(value) for value in magnetic):
            raise HilError('加噪后的磁场测量必须有限')
        pressure_pa = env.pressure_Pa
        if self.baro_noise_stddev_pa:
            pressure_pa += self._baro_random.gauss(0.0, self.baro_noise_stddev_pa)
        if not math.isfinite(pressure_pa) or pressure_pa <= 0:
            raise HilError('加噪后的气压测量必须是有限正值')
        # pressure_alt 与同次加噪测量同源；它是标准气压高度，不是局部z或MSL。
        pressure_alt = 44330.76923076923*(1-(pressure_pa/101325.0)**0.1902632365084836)
        return m.MAVLink_hil_sensor_message(_timestamp(time_usec), *specific_force, *omega, *magnetic,
            pressure_pa/100.0, 0.0, pressure_alt, env.temperature_K-273.15, SENSOR_UPDATED, id=0)

    def gps(self, time_usec: int, state: RigidBodyState):
        m = mavlink_dialect()
        r = self.extrinsics.gps_offset_body_m
        position = add(state.position_ned_m, rotate(state.quaternion_wxyz, r))
        velocity = rotate(state.quaternion_wxyz,
                          add(state.velocity_body_mps, cross(state.angular_velocity_body_rps, r)))
        lat, lon, alt = self._lla(position)
        speed = math.hypot(*velocity[:2])
        course = (round(math.degrees(math.atan2(velocity[1], velocity[0]))*100) % 36000
                  if math.hypot(*velocity[:2]) > 1e-9 else 65535)
        return m.MAVLink_hil_gps_message(_timestamp(time_usec), 3,
            _wire_integer(lat, 1e7, -900000000, 900000000, 'GPS纬度'),
            _wire_integer(lon, 1e7, -1800000000, 1800000000, 'GPS经度'),
            _wire_integer(alt, 1000, -2147483648, 2147483647, 'GPS高度'),
            self.eph, self.epv, _wire_integer(speed, 100, 0, 65534, 'GPS速度'),
            *(_wire_integer(v, 100, -32768, 32767, 'GPS NED速度') for v in velocity),
            course, self.satellites_visible, id=0, yaw=0)

    def truth(self, time_usec: int, state: RigidBodyState, env: EnvBus):
        """真值不进入EKF；加速度按MAVLink标准mG。

        当前PX4 ground_truth解码只除1000，未乘标准g，不能用其ax/ay/az做SI验收。
        """
        m = mavlink_dialect()
        lat, lon, alt = self._lla(state.position_ned_m)
        velocity = rotate(state.quaternion_wxyz, state.velocity_body_mps)
        acceleration = rotate(state.quaternion_wxyz, state.acceleration_body_mps2)
        airspeed = math.hypot(*(velocity[i]-env.wind_ned_mps[i] for i in range(3)))
        return m.MAVLink_hil_state_quaternion_message(_timestamp(time_usec), state.quaternion_wxyz,
            *state.angular_velocity_body_rps,
            _wire_integer(lat, 1e7, -900000000, 900000000, '真值纬度'),
            _wire_integer(lon, 1e7, -1800000000, 1800000000, '真值经度'),
            _wire_integer(alt, 1000, -2147483648, 2147483647, '真值高度'),
            *(_wire_integer(v, 100, -32768, 32767, '真值速度') for v in velocity),
            _wire_integer(airspeed*math.sqrt(env.density_kgpm3/1.225), 100, 0, 65535, '指示空速'),
            _wire_integer(airspeed, 100, 0, 65535, '真空速'),
            *(_wire_integer(v, 1000/STANDARD_GRAVITY, -32768, 32767, '真值加速度mG') for v in acceleration))

    def _lla(self, position):
        return ned_to_geodetic(position, self.nav.latitude_deg, self.nav.longitude_deg, self.nav.altitude_m)

    def sensor_from_values(self, time_usec: int, vals: tuple[float, ...], env: EnvBus):
        m = mavlink_dialect()
        qw, qx, qy, qz = vals[IDX_Q], vals[IDX_Q + 1], vals[IDX_Q + 2], vals[IDX_Q + 3]
        qlen = math.hypot(qw, qx, qy, qz)
        if qlen < 1e-12:
            raise ValueError('四元数长度过小')
        inv = 1. / qlen
        w, x, y, z = qw * inv, -qx * inv, -qy * inv, -qz * inv
        wx, wy, wz = vals[IDX_P_B], vals[IDX_P_B + 1], vals[IDX_P_B + 2]
        alx, aly, alz = vals[IDX_P_DOT], vals[IDX_P_DOT + 1], vals[IDX_P_DOT + 2]
        ax0, ay0, az0 = vals[IDX_ACCB], vals[IDX_ACCB + 1], vals[IDX_ACCB + 2]
        rx, ry, rz = self.extrinsics.imu_offset_body_m
        wxr_x = wy * rz - wz * ry
        wxr_y = wz * rx - wx * rz
        wxr_z = wx * ry - wy * rx
        acc_x = ax0 + (aly * rz - alz * ry) + (wy * wxr_z - wz * wxr_y)
        acc_y = ay0 + (alz * rx - alx * rz) + (wz * wxr_x - wx * wxr_z)
        acc_z = az0 + (alx * ry - aly * rx) + (wx * wxr_y - wy * wxr_x)

        r00 = 1. - 2. * (y * y + z * z)
        r01 = 2. * (x * y - w * z)
        r02 = 2. * (x * z + w * y)
        r10 = 2. * (x * y + w * z)
        r11 = 1. - 2. * (x * x + z * z)
        r12 = 2. * (y * z - w * x)
        r20 = 2. * (x * z - w * y)
        r21 = 2. * (y * z + w * x)
        r22 = 1. - 2. * (x * x + y * y)

        gnx, gny, gnz = env.gravity_ned_mps2
        sf_x = acc_x - (r00 * gnx + r01 * gny + r02 * gnz)
        sf_y = acc_y - (r10 * gnx + r11 * gny + r12 * gnz)
        sf_z = acc_z - (r20 * gnx + r21 * gny + r22 * gnz)

        mnx, mny, mnz = self.magnetic_ned_gauss
        mx = r00 * mnx + r01 * mny + r02 * mnz
        my = r10 * mnx + r11 * mny + r12 * mnz
        mz = r20 * mnx + r21 * mny + r22 * mnz
        if self.mag_noise_stddev_gauss:
            std = self.mag_noise_stddev_gauss
            rng = self._mag_random
            mx += rng.gauss(0.0, std)
            my += rng.gauss(0.0, std)
            mz += rng.gauss(0.0, std)
        if not (math.isfinite(mx) and math.isfinite(my) and math.isfinite(mz)):
            raise HilError('加噪后的磁场测量必须有限')
        pressure_pa = env.pressure_Pa
        if self.baro_noise_stddev_pa:
            pressure_pa += self._baro_random.gauss(0.0, self.baro_noise_stddev_pa)
        if not math.isfinite(pressure_pa) or pressure_pa <= 0.:
            raise HilError('加噪后的气压测量必须是有限正值')
        pressure_alt = 44330.76923076923 * (1. - (pressure_pa / 101325.0) ** 0.1902632365084836)
        return m.MAVLink_hil_sensor_message(
            _timestamp(time_usec), sf_x, sf_y, sf_z, wx, wy, wz, mx, my, mz,
            pressure_pa / 100.0, 0.0, pressure_alt, env.temperature_K - 273.15, SENSOR_UPDATED, id=0)

    def gps_from_values(self, time_usec: int, vals: tuple[float, ...]):
        m = mavlink_dialect()
        q = (vals[IDX_Q], vals[IDX_Q + 1], vals[IDX_Q + 2], vals[IDX_Q + 3])
        r = self.extrinsics.gps_offset_body_m
        pos = (vals[IDX_X_N], vals[IDX_X_N + 1], vals[IDX_X_N + 2])
        vel_b = (vals[IDX_U_B], vals[IDX_U_B + 1], vals[IDX_U_B + 2])
        omega = (vals[IDX_P_B], vals[IDX_P_B + 1], vals[IDX_P_B + 2])
        dr = rotate(q, r)
        position = (pos[0] + dr[0], pos[1] + dr[1], pos[2] + dr[2])
        wxr = (omega[1] * r[2] - omega[2] * r[1],
               omega[2] * r[0] - omega[0] * r[2],
               omega[0] * r[1] - omega[1] * r[0])
        velocity = rotate(q, (vel_b[0] + wxr[0], vel_b[1] + wxr[1], vel_b[2] + wxr[2]))
        lat, lon, alt = self._lla(position)
        speed = math.hypot(velocity[0], velocity[1])
        course = (round(math.degrees(math.atan2(velocity[1], velocity[0])) * 100) % 36000
                  if speed > 1e-9 else 65535)
        return m.MAVLink_hil_gps_message(
            _timestamp(time_usec), 3,
            _wire_integer(lat, 1e7, -900000000, 900000000, 'GPS纬度'),
            _wire_integer(lon, 1e7, -1800000000, 1800000000, 'GPS经度'),
            _wire_integer(alt, 1000, -2147483648, 2147483647, 'GPS高度'),
            self.eph, self.epv, _wire_integer(speed, 100, 0, 65534, 'GPS速度'),
            *(_wire_integer(v, 100, -32768, 32767, 'GPS NED速度') for v in velocity),
            course, self.satellites_visible, id=0, yaw=0)

    def truth_from_values(self, time_usec: int, vals: tuple[float, ...], env: EnvBus):
        m = mavlink_dialect()
        q = quaternion((vals[IDX_Q], vals[IDX_Q + 1], vals[IDX_Q + 2], vals[IDX_Q + 3]))
        pos = (vals[IDX_X_N], vals[IDX_X_N + 1], vals[IDX_X_N + 2])
        vel_b = (vals[IDX_U_B], vals[IDX_U_B + 1], vals[IDX_U_B + 2])
        acc_b = (vals[IDX_ACCB], vals[IDX_ACCB + 1], vals[IDX_ACCB + 2])
        omega = (vals[IDX_P_B], vals[IDX_P_B + 1], vals[IDX_P_B + 2])
        lat, lon, alt = self._lla(pos)
        velocity = rotate(q, vel_b)
        acceleration = rotate(q, acc_b)
        wn = env.wind_ned_mps
        airspeed = math.hypot(velocity[0] - wn[0], velocity[1] - wn[1], velocity[2] - wn[2])
        return m.MAVLink_hil_state_quaternion_message(
            _timestamp(time_usec), q, *omega,
            _wire_integer(lat, 1e7, -900000000, 900000000, '真值纬度'),
            _wire_integer(lon, 1e7, -1800000000, 1800000000, '真值经度'),
            _wire_integer(alt, 1000, -2147483648, 2147483647, '真值高度'),
            *(_wire_integer(v, 100, -32768, 32767, '真值速度') for v in velocity),
            _wire_integer(airspeed * math.sqrt(env.density_kgpm3 / 1.225), 100, 0, 65535, '指示空速'),
            _wire_integer(airspeed, 100, 0, 65535, '真空速'),
            *(_wire_integer(v, 1000 / STANDARD_GRAVITY, -32768, 32767, '真值加速度mG') for v in acceleration))


def _timestamp(value: int) -> int:
    if not isinstance(value, int) or not 0 <= value <= 0xFFFFFFFFFFFFFFFF:
        raise ValueError('HIL时间戳必须为uint64微秒')
    return value


def normalized_controls(message, indices=CJ_CONTROL_INDICES) -> tuple[float, ...]:
    """不把PWM微秒、可逆电机负数或越界值悄悄夹紧为合法油门。"""
    m = mavlink_dialect()
    if message.get_type() != 'HIL_ACTUATOR_CONTROLS':
        raise HilError('预期 HIL_ACTUATOR_CONTROLS')
    if not message.mode & m.MAV_MODE_FLAG_SAFETY_ARMED:
        return (0.0,)*4
    if tuple(sorted(indices)) != (0, 1, 2, 3):
        raise HilError('四电机映射必须为前四个非可逆输出的排列')
    result = tuple(float(message.controls[i]) for i in indices)
    if not all(math.isfinite(v) and 0 <= v <= 1 for v in result):
        raise HilError('已解锁PX4电机输出必须是[0,1]有限归一化值')
    return result


class HilUdp:
    """每机独占已知UDP端点，主动首包解除PX4 recvfrom，随后立即发有效传感器。

    receive()/controls()的now_s必须来自同一活动时间钟；生产调用用仿真时间，暂停不老化。
    启动/进程失联的墙钟监督由launcher负责。flags bit0不作为控制完成屏障。
    """
    def __init__(self, local: tuple[str, int], peer: tuple[str, int], expected_system_id: int,
                 actuator_timeout_s: float = 1.0, system_id: int = 255, component_id: int = 51):
        m = mavlink_dialect()
        if not 1 <= expected_system_id <= 255 or not 1 <= system_id <= 255 or not 1 <= component_id <= 255:
            raise ValueError('MAVLink system/component ID越界')
        self.timeout = finite(actuator_timeout_s, '执行器超时')
        if self.timeout <= 0:
            raise ValueError('执行器超时必须为正')
        self.peer = (socket.gethostbyname(peer[0]), int(peer[1]))
        self.expected_system_id = expected_system_id
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.socket.bind(local)
            self.socket.setblocking(False)
        except BaseException:
            self.socket.close()
            raise
        self.encoder = m.MAVLink(None, srcSystem=system_id, srcComponent=component_id)
        self.decoder = m.MAVLink(None)
        self.last_controls = None
        self.last_receive_s = None
        self.last_actuator_timestamp = None
        self.received_messages = 0
        self.ignored_datagrams = 0

    @property
    def local_address(self):
        return self.socket.getsockname()

    def close(self):
        self.socket.close()

    def send(self, message):
        data = message.pack(self.encoder)
        self.encoder.seq = (self.encoder.seq+1) & 255
        self.socket.sendto(data, self.peer)
        return data

    def handshake(self):
        m = mavlink_dialect()
        self.send(m.MAVLink_heartbeat_message(m.MAV_TYPE_GENERIC, m.MAV_AUTOPILOT_INVALID,
                                              0, 0, m.MAV_STATE_ACTIVE, 3))

    def receive(self, now_s: float) -> list:
        now = finite(now_s, '执行器接收时间')
        result = []
        # 有界drain，避免异常发送端令Gazebo当前步永不返回。
        for _ in range(256):
            try:
                payload, address = self.socket.recvfrom(65535)
            except BlockingIOError:
                break
            if address != self.peer:
                self.ignored_datagrams += 1
                continue
            try:
                messages = self.decoder.parse_buffer(payload) or []
            except Exception as error:
                raise HilError('PX4 UDP MAVLink数据损坏') from error
            for message in messages:
                if message.get_srcSystem() != self.expected_system_id:
                    self.ignored_datagrams += 1
                    continue
                result.append(message)
                self.received_messages += 1
                if message.get_type() == 'HIL_ACTUATOR_CONTROLS':
                    stamp = int(message.time_usec)
                    if self.last_actuator_timestamp is not None and stamp < self.last_actuator_timestamp:
                        raise HilError('PX4执行器时间倒退；不能复用旧时钟实例')
                    self.last_controls = normalized_controls(message)
                    self.last_receive_s = now
                    self.last_actuator_timestamp = stamp
        return result

    def controls(self, now_s: float, allow_bootstrap: bool = False) -> tuple[float, ...]:
        now = finite(now_s, '执行器查询时间')
        if self.last_receive_s is None:
            if allow_bootstrap:
                return (0.0,)*4
            raise HilError('尚未收到PX4执行器输出')
        if now < self.last_receive_s or now-self.last_receive_s > self.timeout:
            raise HilError('PX4执行器失联或活动时钟倒退；禁止保持旧油门')
        return self.last_controls
