"""Gazebo基座与CJ质心之间的出生状态和输出转换。"""
from __future__ import annotations

from pathlib import Path
import math
import sys

import numpy as np

try:
    from .environment import NavInit, rotate, vector
    from .model import IDX_ACCB, IDX_DCM, IDX_P_B, IDX_P_DOT, IDX_U_B, IDX_X_N
except ImportError:
    from environment import NavInit, rotate, vector
    from model import IDX_ACCB, IDX_DCM, IDX_P_B, IDX_P_DOT, IDX_U_B, IDX_X_N

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'kinematic'))
from cj_playback import S_NED_TO_ENU, D_FLU_TO_FRD, _rotation_quaternion, transform_row


def initial_navigation(snapshot, cg_flu_m) -> NavInit:
    """world原点即本地导航原点，不能旋转整个导航系来模拟出生航向。"""
    cg = np.asarray(vector(cg_flu_m, name='名义CG外参'))
    q = snapshot.base_quaternion_wxyz
    rotation = np.column_stack([rotate(q, axis) for axis in np.eye(3)])
    r_world = rotation @ cg
    p_cg = np.asarray(snapshot.base_position_enu) + r_world
    omega_world = np.asarray(snapshot.base_angular_velocity_enu)
    v_cg = np.asarray(snapshot.base_linear_velocity_enu) + np.cross(omega_world, r_world)
    body_to_ned = S_NED_TO_ENU.T @ rotation @ D_FLU_TO_FRD
    q_nb = _rotation_quaternion(body_to_ned)
    meta = snapshot.worldmeta
    return NavInit(tuple(S_NED_TO_ENU.T @ p_cg),
                   tuple(D_FLU_TO_FRD @ rotation.T @ v_cg), tuple(q_nb),
                   tuple(D_FLU_TO_FRD @ rotation.T @ omega_world),
                   meta['latitude_deg'], meta['longitude_deg'], meta['elevation_m'])


def cg_position_enu(output):
    return S_NED_TO_ENU @ [output[f'state.{key}'] for key in ('x_n_m', 'y_n_m', 'z_n_m')]


def cg_position_enu_from_values(vals: tuple[float, ...]) -> tuple[float, float, float]:
    return (vals[IDX_X_N + 1], vals[IDX_X_N], -vals[IDX_X_N + 2])


def trajectory(output, time_ns, cg_flu_m):
    """输出转换沿用已验证的CG杆臂数学；正式链路不附加回放anchor。"""
    return transform_row({'time': time_ns / 1e9, **output}, cg_flu_m, (0., 0., 0.))


def trajectory_from_values(vals: tuple[float, ...], time_ns: int,
                           cg_flu_m: tuple[float, float, float]) -> tuple[float, ...]:
    """与 transform_row(..., anchor=(0,0,0)) 严格等价的纯标量快速路径。"""
    time_s = time_ns * 1e-9
    if not math.isfinite(time_s):
        raise ValueError('采样时间必须有限')
    cgx, cgy, cgz = cg_flu_m
    d = IDX_DCM
    c00, c10, c20 = vals[d], vals[d + 1], vals[d + 2]
    c01, c11, c21 = vals[d + 3], vals[d + 4], vals[d + 5]
    c02, c12, c22 = vals[d + 6], vals[d + 7], vals[d + 8]
    r00 = c00 * c00 + c01 * c01 + c02 * c02
    r11 = c10 * c10 + c11 * c11 + c12 * c12
    r22 = c20 * c20 + c21 * c21 + c22 * c22
    r01 = c00 * c10 + c01 * c11 + c02 * c12
    r02 = c00 * c20 + c01 * c21 + c02 * c22
    r12 = c10 * c20 + c11 * c21 + c12 * c22
    det = c00 * (c11 * c22 - c12 * c21) - c01 * (c10 * c22 - c12 * c20) + c02 * (c10 * c21 - c11 * c20)
    if not (math.isfinite(det) and abs(r00 - 1.) <= 1e-8 and abs(r11 - 1.) <= 1e-8 and
            abs(r22 - 1.) <= 1e-8 and abs(r01) <= 1e-8 and abs(r02) <= 1e-8 and
            abs(r12) <= 1e-8 and abs(det - 1.) <= 1e-8):
        raise ValueError(f't={time_s:.17g} 的 DCM_n2b 不是有效的正交旋转矩阵')
    # B = S_NED_TO_ENU @ C^T
    b00, b01, b02 = c01, c11, c21
    b10, b11, b12 = c00, c10, c20
    b20, b21, b22 = -c02, -c12, -c22
    # R = B @ diag(1, -1, -1)
    R00, R01, R02 = b00, -b01, -b02
    R10, R11, R12 = b10, -b11, -b12
    R20, R21, R22 = b20, -b21, -b22

    cg_e, cg_n, cg_u = vals[IDX_X_N + 1], vals[IDX_X_N], -vals[IDX_X_N + 2]
    ub, vb, wb = vals[IDX_U_B], vals[IDX_U_B + 1], vals[IDX_U_B + 2]
    ve = b00 * ub + b01 * vb + b02 * wb
    vn = b10 * ub + b11 * vb + b12 * wb
    vu = b20 * ub + b21 * vb + b22 * wb

    ab0, ab1, ab2 = vals[IDX_ACCB], vals[IDX_ACCB + 1], vals[IDX_ACCB + 2]
    ae = b00 * ab0 + b01 * ab1 + b02 * ab2
    an = b10 * ab0 + b11 * ab1 + b12 * ab2
    au = b20 * ab0 + b21 * ab1 + b22 * ab2

    pb, qb, rb = vals[IDX_P_B], vals[IDX_P_B + 1], vals[IDX_P_B + 2]
    wx = b00 * pb + b01 * qb + b02 * rb
    wy = b10 * pb + b11 * qb + b12 * rb
    wz = b20 * pb + b21 * qb + b22 * rb

    pd, qd, rd = vals[IDX_P_DOT], vals[IDX_P_DOT + 1], vals[IDX_P_DOT + 2]
    alx = b00 * pd + b01 * qd + b02 * rd
    aly = b10 * pd + b11 * qd + b12 * rd
    alz = b20 * pd + b21 * qd + b22 * rd

    lx = R00 * cgx + R01 * cgy + R02 * cgz
    ly = R10 * cgx + R11 * cgy + R12 * cgz
    lz = R20 * cgx + R21 * cgy + R22 * cgz

    px, py, pz = cg_e - lx, cg_n - ly, cg_u - lz
    wxr_x = wy * lz - wz * ly
    wxr_y = wz * lx - wx * lz
    wxr_z = wx * ly - wy * lx
    bvx, bvy, bvz = ve - wxr_x, vn - wxr_y, vu - wxr_z

    axr_x = aly * lz - alz * ly
    axr_y = alz * lx - alx * lz
    axr_z = alx * ly - aly * lx
    wwxr_x = wy * wxr_z - wz * wxr_y
    wwxr_y = wz * wxr_x - wx * wxr_z
    wwxr_z = wx * wxr_y - wy * wxr_x
    bax, bay, baz = ae - axr_x - wwxr_x, an - axr_y - wwxr_y, au - axr_z - wwxr_z

    trace = R00 + R11 + R22
    if trace > 0.:
        scale = math.sqrt(trace + 1.) * 2.
        qw = 0.25 * scale
        qx = (R21 - R12) / scale
        qy = (R02 - R20) / scale
        qz = (R10 - R01) / scale
    elif R00 >= R11 and R00 >= R22:
        scale = math.sqrt(1. + R00 - R11 - R22) * 2.
        qw = (R21 - R12) / scale
        qx = 0.25 * scale
        qy = (R10 + R01) / scale
        qz = (R20 + R02) / scale
    elif R11 >= R22:
        scale = math.sqrt(1. + R11 - R00 - R22) * 2.
        qw = (R02 - R20) / scale
        qx = (R01 + R10) / scale
        qy = 0.25 * scale
        qz = (R21 + R12) / scale
    else:
        scale = math.sqrt(1. + R22 - R00 - R11) * 2.
        qw = (R10 - R01) / scale
        qx = (R02 + R20) / scale
        qy = (R12 + R21) / scale
        qz = 0.25 * scale
    qnorm = math.hypot(qw, qx, qy, qz)
    if qw < 0.:
        qnorm = -qnorm
    qw, qx, qy, qz = qw / qnorm, qx / qnorm, qy / qnorm, qz / qnorm

    result = (time_s, px, py, pz, qw, qx, qy, qz, bvx, bvy, bvz,
              wx, wy, wz, bax, bay, baz, alx, aly, alz)
    if not all(map(math.isfinite, result)):
        raise ValueError(f't={time_s:.17g} 的轨迹转换出现非有限数值')
    return result
