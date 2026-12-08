"""正式CJ ABI与Python绑定；检查元数据不会初始化或积分模型。"""
from __future__ import annotations

import ctypes as ct
from pathlib import Path
import math

ABI_VERSION = 2
STEP_NS = 1_000_000


class Environment(ct.Structure):
    _fields_ = [('gravity_ned_mps2', ct.c_double * 3), ('wind_ned_mps', ct.c_double * 3),
                ('temperature_K', ct.c_double), ('pressure_Pa', ct.c_double),
                ('density_kgpm3', ct.c_double), ('speed_of_sound_mps', ct.c_double),
                ('terrain15_m', ct.c_double * 15)]


class NavInit(ct.Structure):
    _fields_ = [('position_ned_m', ct.c_double * 3), ('velocity_body_mps', ct.c_double * 3),
                ('attitude_q_nb', ct.c_double * 4), ('body_rates_rps', ct.c_double * 3),
                ('origin_lla', ct.c_double * 3)]


STATE_SCALARS = ('u_b_dot v_b_dot w_b_dot p_b_dot q_b_dot r_b_dot phi_dot theta_dot psi_dot '
                 'x_n_dot y_n_dot z_n_dot u_b_mps v_b_mps w_b_mps p_b_rps q_b_rps r_b_rps '
                 'phi_rad theta_rad psi_rad phi_deg theta_deg psi_deg x_n_m y_n_m z_n_m '
                 'h_m V_TAS_mps Mach alpha_rad beta_rad alpha_deg beta_deg gamma_n_deg chi_n_deg').split()
STATE_VECTORS = [('WindB_vec', 3), ('Accb_mps2', 3), ('PosGPS_vec', 3),
                 ('gravity_vec', 3), ('DCM_n2b', 9), ('q', 4)]
OUTPUT_KEYS = ([f'state.{key}' for key in STATE_SCALARS] +
               [f'state.{key}[{i}]' for key, count in STATE_VECTORS for i in range(1, count + 1)] +
               [f'atmosphere.{key}' for key in ('Temperature_K', 'SoundSpeed_mps', 'AirPressure_Pa', 'AirDensity_kgpm3')] +
               [f'force_moment.{key}[{i}]' for key in ('F_b_N', 'M_b_Nm') for i in range(1, 4)] +
               [f'rpm.RPM{i}' for i in range(1, 5)])


class Output(ct.Structure):
    _fields_ = [('values', ct.c_double * 75)]

    def flatten(self):
        return dict(zip(OUTPUT_KEYS, self.values))


def inspect_model(library: Path | str) -> dict:
    """只读预检，明确拒绝旧接口；不调用initialize，不创建任何运行目录。"""
    path = Path(library).resolve(strict=True)
    lib = ct.CDLL(str(path))
    expected = {'cj_model_abi_version': (ct.c_uint32, ABI_VERSION),
                'cj_model_environment_size': (ct.c_size_t, ct.sizeof(Environment)),
                'cj_model_nav_size': (ct.c_size_t, ct.sizeof(NavInit)),
                'cj_model_output_size': (ct.c_size_t, ct.sizeof(Output)),
                'cj_model_step_ns': (ct.c_int64, STEP_NS)}
    metadata = {'library': str(path)}
    for name, (kind, value) in expected.items():
        try:
            function = getattr(lib, name)
        except AttributeError as error:
            raise ValueError(f'正式链路尚未就绪：库缺少新环境ABI函数 {name}') from error
        function.argtypes, function.restype = [], kind
        actual = function()
        if actual != value:
            raise ValueError(f'正式链路尚未就绪：{name}={actual}，需要{value}')
        metadata[name] = actual
    for name in ('cj_model_initialize', 'cj_model_evaluate', 'cj_model_prepare', 'cj_model_advance', 'cj_model_time'):
        if not hasattr(lib, name):
            raise ValueError(f'正式链路尚未就绪：库缺少{name}')
    return metadata


def _structure(cls, values):
    """接受有flat方法的契约对象或已经匹配的ctypes结构。"""
    if isinstance(values, cls):
        return values
    flat = values.flat() if hasattr(values, 'flat') else values
    flat = list(flat)
    if len(flat) != ct.sizeof(cls) // 8 or not all(math.isfinite(x) for x in flat):
        raise ValueError(f'{cls.__name__}长度或有限性不符合接口')
    array = (ct.c_double * len(flat))(*flat)
    return cls.from_buffer_copy(array)


class Plant:
    """每实例须在独立进程创建，进程内只初始化一次。"""
    def __init__(self, library):
        self.metadata = inspect_model(library)
        self.lib = ct.CDLL(self.metadata['library'])
        self.lib.cj_model_initialize.argtypes = [ct.POINTER(NavInit), ct.POINTER(ct.c_double),
                                                ct.POINTER(Environment), ct.POINTER(Output)]
        self.lib.cj_model_initialize.restype = ct.c_int
        self.lib.cj_model_advance.argtypes = [ct.POINTER(ct.c_double), ct.POINTER(Environment), ct.POINTER(Output)]
        self.lib.cj_model_advance.restype = ct.c_int
        self.lib.cj_model_evaluate.argtypes = self.lib.cj_model_advance.argtypes
        self.lib.cj_model_evaluate.restype = ct.c_int
        self.lib.cj_model_prepare.argtypes = self.lib.cj_model_advance.argtypes
        self.lib.cj_model_prepare.restype = ct.c_int
        self.lib.cj_model_time.argtypes, self.lib.cj_model_time.restype = [], ct.c_double
        self.started = False
        self.time_ns = 0

    @staticmethod
    def motors(values):
        values = list(values)
        if len(values) != 4 or not all(math.isfinite(x) and 0 <= x <= 1 for x in values):
            raise ValueError('四电机指令必须是[0,1]内有限数')
        return (ct.c_double * 4)(*values)

    def initialize(self, nav, motors, environment):
        if self.started:
            raise RuntimeError('禁止重复初始化；每机使用独立进程')
        out = Output()
        nav, environment = _structure(NavInit, nav), _structure(Environment, environment)
        status = self.lib.cj_model_initialize(ct.byref(nav), self.motors(motors), ct.byref(environment), ct.byref(out))
        self.started = True
        return self._output(status, out, 0)

    def advance(self, motors, environment):
        if not self.started:
            raise RuntimeError('模型尚未初始化')
        out = Output()
        environment = _structure(Environment, environment)
        status = self.lib.cj_model_advance(self.motors(motors), ct.byref(environment), ct.byref(out))
        return self._output(status, out, self.time_ns + STEP_NS)

    def evaluate(self, motors, environment):
        if not self.started:
            raise RuntimeError('模型尚未初始化')
        out = Output()
        environment = _structure(Environment, environment)
        status = self.lib.cj_model_evaluate(self.motors(motors), ct.byref(environment), ct.byref(out))
        return self._output(status, out, self.time_ns)

    def prepare(self, motors, environment):
        if not self.started:
            raise RuntimeError('模型尚未初始化')
        out = Output()
        environment = _structure(Environment, environment)
        status = self.lib.cj_model_prepare(self.motors(motors), ct.byref(environment), ct.byref(out))
        return self._output(status, out, self.time_ns)

    def _output(self, status, out, expected_ns):
        if status:
            raise RuntimeError(f'CJ模型计算失败：{status}')
        actual = self.lib.cj_model_time()
        if not math.isfinite(actual) or abs(actual - expected_ns / 1e9) > 1e-10:
            raise RuntimeError(f'模型时钟错误：{actual}，需要{expected_ns / 1e9}')
        if not all(math.isfinite(x) for x in out.values):
            raise RuntimeError('模型输出含非有限值')
        self.time_ns = expected_ns
        return out.flatten()
