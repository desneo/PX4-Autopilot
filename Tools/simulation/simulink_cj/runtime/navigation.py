"""Gazebo基座与CJ质心之间的出生状态和输出转换。"""
from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

try:
    from .environment import NavInit, rotate, vector
except ImportError:
    from environment import NavInit, rotate, vector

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


def trajectory(output, time_ns, cg_flu_m):
    """输出转换沿用已验证的CG杆臂数学；正式链路不附加回放anchor。"""
    return transform_row({'time': time_ns / 1e9, **output}, cg_flu_m, (0., 0., 0.))
