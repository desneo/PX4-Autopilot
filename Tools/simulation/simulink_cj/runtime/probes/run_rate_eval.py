#!/usr/bin/env python3
"""隔离式 CJ/PX4/Gazebo 多工况角速率闭环评估探针（起降/三轴阶跃/低油门大角速率/高速大推力）。"""
from __future__ import annotations

import argparse
import configparser
import glob
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import sys
import time
import uuid

import numpy as np

RUNTIME = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RUNTIME))
sys.path.insert(0, str(RUNTIME / 'probes'))

import launcher
import run_closed_loop as base
from lifecycle import Registry, identity_matches, write_json


def clip(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


def parse_param_override(item: str) -> tuple[str, str]:
    if '=' not in item:
        raise argparse.ArgumentTypeError(f'参数覆盖必须为 KEY=VALUE 格式：{item}')
    key, value = item.split('=', 1)
    key = key.strip()
    value = value.strip()
    if not re.fullmatch(r'[A-Z0-9_]+', key):
        raise argparse.ArgumentTypeError(f'非法 PX4 参数名：{key}')
    try:
        float(value)
    except ValueError as err:
        raise argparse.ArgumentTypeError(f'非法 PX4 参数值：{item}') from err
    return key, value


def build_parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--library', type=Path, required=True, help='明确指定 ABI2 模型 .so')
    p.add_argument('--config', type=Path, default=RUNTIME / 'config.ini')
    p.add_argument('--name', default='rate_eval_' + time.strftime('%Y%m%d_%H%M%S'))
    p.add_argument('--step', type=float, choices=(.001, .004), default=.004)
    p.add_argument('--wall-timeout', type=float, default=300.)
    p.add_argument('--height', type=float, default=.5)
    p.add_argument('--port-base', type=int, default=31000)
    p.add_argument('--param', dest='params', action='append', type=parse_param_override, default=[],
                   help='临时覆盖运行副本中的 PX4 参数（可重复，格式 KEY=VALUE）')
    return p


class EvalMonitor:
    """专属隔离 MAVLink 收发器：监听状态并发送 50Hz SET_ATTITUDE_TARGET。"""

    def __init__(self, port: int, log_path: Path, system_id: int):
        from hil import mavlink_dialect
        self.dialect = mavlink_dialect()
        self.decoder = self.dialect.MAVLink(None)
        self.encoder = self.dialect.MAVLink(None, srcSystem=254, srcComponent=190)
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(('127.0.0.1', port + 1))
        self.socket.setblocking(False)
        self.peer = ('127.0.0.1', port)
        self.system_id = system_id
        self.log = log_path.open('x', encoding='utf-8')
        self.armed: bool | None = None
        self.landed: int | None = None
        self.custom_mode: int | None = None
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.rollspeed = 0.0
        self.pitchspeed = 0.0
        self.yawspeed = 0.0
        self.alt_m = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.last_hb = 0.0
        self.count = 0

    def _send(self, msg):
        self.socket.sendto(msg.pack(self.encoder), self.peer)
        self.encoder.seq = (self.encoder.seq + 1) & 255

    def send_body_rate(self, sim_time_s: float, p_rad: float, q_rad: float, r_rad: float, thrust: float):
        # type_mask = 128 (ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE): body rates + collective thrust
        msg = self.dialect.MAVLink_set_attitude_target_message(
            int(max(0.0, sim_time_s) * 1000.0) & 0xFFFFFFFF,
            self.system_id,
            1,
            128,
            [1.0, 0.0, 0.0, 0.0],
            float(p_rad),
            float(q_rad),
            float(r_rad),
            float(clip(thrust, 0.0, 1.0)),
        )
        self._send(msg)

    def poll(self):
        now = time.monotonic()
        if now - self.last_hb > 0.5:
            hb = self.dialect.MAVLink_heartbeat_message(
                self.dialect.MAV_TYPE_GCS,
                self.dialect.MAV_AUTOPILOT_INVALID,
                0, 0,
                self.dialect.MAV_STATE_ACTIVE,
                3,
            )
            self._send(hb)
            self.last_hb = now
        for _ in range(512):
            try:
                data, peer = self.socket.recvfrom(65535)
            except BlockingIOError:
                break
            if peer != self.peer:
                continue
            for msg in self.decoder.parse_buffer(data) or []:
                if msg.get_srcSystem() != self.system_id or msg.get_srcComponent() != 1:
                    continue
                self.count += 1
                mtype = msg.get_type()
                if mtype == 'HEARTBEAT':
                    self.armed = bool(msg.base_mode & 128)
                    self.custom_mode = int(msg.custom_mode)
                elif mtype == 'EXTENDED_SYS_STATE':
                    self.landed = int(msg.landed_state)
                elif mtype == 'ATTITUDE':
                    self.roll = float(msg.roll)
                    self.pitch = float(msg.pitch)
                    self.yaw = float(msg.yaw)
                    self.rollspeed = float(msg.rollspeed)
                    self.pitchspeed = float(msg.pitchspeed)
                    self.yawspeed = float(msg.yawspeed)
                elif mtype == 'LOCAL_POSITION_NED':
                    self.alt_m = -float(msg.z)
                    self.vx = float(msg.vx)
                    self.vy = float(msg.vy)
                    self.vz = float(msg.vz)
                if mtype in ('HEARTBEAT', 'EXTENDED_SYS_STATE'):
                    self.log.write(json.dumps({'wall_mono': now, 'message': msg.to_dict()}, ensure_ascii=False) + '\n')
        self.log.flush()

    def close(self):
        self.socket.close()
        self.log.close()


def read_airframe_param(airframe_path: Path, key: str, default: float) -> float:
    val = default
    for line in airframe_path.read_text(encoding='utf-8').splitlines():
        m = re.match(rf'^\s*param\s+set(?:-default)?\s+{re.escape(key)}\s+(\S+)', line)
        if m:
            try:
                val = float(m.group(1))
            except ValueError:
                pass
    return val


def build_offboard_schedule(t_hover: float, t_min: float):
    """构建确定性 Offboard 多工况激励序列（相对于 Offboard 开始时刻的秒数）。"""
    # 每项为 (name, duration_s, mode, spec)
    # mode='level': 自动回平 + 高度保持 (target_alt)
    # mode='doublet': 对称三段双脉冲 (+A for T, -A for 2T, +A for T)，零净角度积分
    # mode='low_thrust_stress': 低油门大角速率复合激励（复现 05_51_39.ulg）
    # mode='high_speed_dash': 高推力大俯冲角前飞冲刺 + 高速段双脉冲
    return [
        ('pre_offboard_settle', 1.2, 'level', {'alt': 22.0}),
        ('roll_step_1p5', 1.6, 'doublet', {'axis': 'roll', 'amp': 1.5, 'half_t': 0.40, 'thrust': t_hover}),
        ('recover_1', 1.5, 'level', {'alt': 22.0}),
        ('roll_step_2p5', 1.2, 'doublet', {'axis': 'roll', 'amp': 2.5, 'half_t': 0.30, 'thrust': t_hover}),
        ('recover_2', 1.5, 'level', {'alt': 22.0}),
        ('pitch_step_1p5', 1.6, 'doublet', {'axis': 'pitch', 'amp': 1.5, 'half_t': 0.40, 'thrust': t_hover}),
        ('recover_3', 1.5, 'level', {'alt': 22.0}),
        ('pitch_step_2p5', 1.2, 'doublet', {'axis': 'pitch', 'amp': 2.5, 'half_t': 0.30, 'thrust': t_hover}),
        ('recover_4', 1.5, 'level', {'alt': 22.0}),
        ('yaw_step_1p5', 2.0, 'doublet', {'axis': 'yaw', 'amp': 1.5, 'half_t': 0.50, 'thrust': t_hover}),
        ('recover_5', 1.2, 'level', {'alt': 22.0}),
        ('yaw_step_2p0', 1.6, 'doublet', {'axis': 'yaw', 'amp': 2.0, 'half_t': 0.40, 'thrust': t_hover}),
        ('climb_for_low_thr', 3.2, 'level', {'alt': 42.0}),
        ('low_thrust_stress', 2.4, 'low_thrust_stress', {'thrust': max(t_min + 0.005, 0.065)}),
        ('recover_after_low_thr', 2.5, 'level', {'alt': 30.0}),
        ('high_speed_accel', 2.8, 'high_speed_accel', {'pitch_rad': -1.02, 'thrust': 0.34}),
        ('high_speed_maneuver', 1.4, 'high_speed_maneuver', {'thrust': 0.30}),
        ('high_speed_flare', 2.2, 'level', {'alt': 28.0}),
    ]


def compute_offboard_cmd(mode: str, spec: dict, tau: float, mon: EvalMonitor, t_hover: float, t_min: float):
    """根据当前阶段与实时姿态计算 (p_sp, q_sp, r_sp, thrust)。"""
    if mode == 'level':
        z_ref = spec['alt']
        p = clip(-4.0 * mon.roll, -2.5, 2.5)
        q = clip(-4.0 * mon.pitch, -2.5, 2.5)
        r = 0.0
        climb_rate = -mon.vz
        # 低倾角补偿推力，防止恢复期大幅掉高
        cos_tilt = max(0.5, math.cos(mon.roll) * math.cos(mon.pitch))
        t = (t_hover / cos_tilt) + 0.014 * (z_ref - mon.alt_m) - 0.022 * climb_rate
        return p, q, r, clip(t, max(t_min, 0.07), 0.50)

    if mode == 'doublet':
        ht = spec['half_t']
        amp = spec['amp']
        if tau < ht:
            val = amp
        elif tau < 3.0 * ht:
            val = -amp
        else:
            val = amp
        p = val if spec['axis'] == 'roll' else clip(-3.0 * mon.roll, -1.5, 1.5)
        q = val if spec['axis'] == 'pitch' else clip(-3.0 * mon.pitch, -1.5, 1.5)
        r = val if spec['axis'] == 'yaw' else 0.0
        cos_tilt = max(0.6, math.cos(mon.roll) * math.cos(mon.pitch))
        t = clip(spec['thrust'] / cos_tilt, t_min + 0.01, 0.45)
        return p, q, r, t

    if mode == 'low_thrust_stress':
        # 复现 05_51_39.ulg 低油门（0.065）+ 组合大角速率（±2.5 rad/s）压力
        t = spec['thrust']
        if tau < 0.30:
            p, q, r = 2.5, -2.0, 2.0
        elif tau < 0.90:
            p, q, r = -2.5, 2.0, -2.0
        elif tau < 1.50:
            p, q, r = 2.5, -2.2, 2.0
        elif tau < 2.10:
            p, q, r = -2.0, 2.2, -1.8
        else:
            p, q, r = 1.0, -1.0, 0.0
        return p, q, r, t

    if mode == 'high_speed_accel':
        # 大推力俯冲加速至 20-30 m/s
        p = clip(-3.5 * mon.roll, -2.0, 2.0)
        q = clip(4.0 * (spec['pitch_rad'] - mon.pitch), -2.5, 2.5)
        r = 0.0
        climb_rate = -mon.vz
        t = clip(spec['thrust'] + 0.008 * (32.0 - mon.alt_m) - 0.015 * climb_rate, 0.24, 0.55)
        return p, q, r, t

    if mode == 'high_speed_maneuver':
        # 高速大推力下注入滚转/俯仰双脉冲，直接验证高推力段不失稳
        if tau < 0.35:
            p, q, r = 2.0, 1.5, 0.0
        elif tau < 1.05:
            p, q, r = -2.0, -1.0, 0.0
        else:
            p, q, r = 2.0, 0.5, 0.0
        return p, q, r, spec['thrust']

    return 0.0, 0.0, 0.0, t_hover


def _fft_peak_band(sig: np.ndarray, dt: float, f_lo: float = 4.0, f_hi: float = 10.0) -> tuple[float, float]:
    if len(sig) < 16 or dt <= 0:
        return 0.0, 0.0
    x = sig - np.mean(sig)
    freqs = np.fft.rfftfreq(len(x), d=dt)
    mag = np.abs(np.fft.rfft(x)) / len(x) * 2.0
    band = (freqs >= f_lo) & (freqs <= f_hi)
    if not np.any(band):
        return 0.0, 0.0
    idx = int(np.argmax(mag[band]))
    return float(freqs[band][idx]), float(mag[band][idx])


def _step_metrics(t: np.ndarray, sp: np.ndarray, y: np.ndarray, amp: float, half_t: float, settle_deadband_s: float = 0.15) -> dict:
    """计算首段正向阶跃（0..half_t）的上升时间与超调，以及整段双脉冲跟踪误差。"""
    if len(t) < 10:
        return {}
    t_rel = t - t[0]
    m1 = t_rel <= half_t
    rise_ms = None
    overshoot_pct = None
    if np.sum(m1) >= 5 and abs(amp) > 0.1:
        t1 = t_rel[m1]
        y1 = y[m1]
        sgn = 1.0 if amp > 0 else -1.0
        yn = y1 * sgn
        target = abs(amp)
        i10 = np.where(yn >= 0.10 * target)[0]
        i90 = np.where(yn >= 0.90 * target)[0]
        if len(i10) and len(i90) and i90[0] >= i10[0]:
            rise_ms = float((t1[i90[0]] - t1[i10[0]]) * 1000.0)
        peak = float(np.max(yn))
        overshoot_pct = float(max(0.0, (peak - target) / target * 100.0))
    err = y - sp
    # 基于实际 vehicle_rates_setpoint 跳变沿剔除固有物理过渡段，避免 UDP 抖动把跳变沿算入稳态误差
    jump_idx = np.where(np.abs(np.diff(sp)) > 0.5)[0] + 1
    edges = np.concatenate(([0.0], t_rel[jump_idx])) if len(jump_idx) else np.array([0.0, half_t, 3.0 * half_t])
    settled_mask = np.ones_like(t_rel, dtype=bool)
    for ed in edges:
        settled_mask &= ~((t_rel >= ed) & (t_rel < ed + settle_deadband_s))
    settled_rms = float(np.sqrt(np.mean(err[settled_mask] ** 2))) if np.any(settled_mask) else float(np.sqrt(np.mean(err ** 2)))
    dt = float(np.median(np.diff(t)))
    pf, pm = _fft_peak_band(err, dt)
    return {
        'rise_time_10_90_ms': None if rise_ms is None else round(rise_ms, 1),
        'overshoot_pct': None if overshoot_pct is None else round(overshoot_pct, 2),
        'rms_err_rps': round(float(np.sqrt(np.mean(err ** 2))), 4),
        'settled_rms_err_rps': round(settled_rms, 4),
        'max_err_rps': round(float(np.max(np.abs(err))), 4),
        'fft_4_10hz_freq': round(pf, 2),
        'fft_4_10hz_amp': round(pm, 4),
    }


def analyze_ulg(ulg_path: Path, stage_windows: list[dict]) -> dict:
    from pyulog import ULog
    u = ULog(str(ulg_path))

    def get(name):
        for d in u.data_list:
            if d.name == name:
                return d.data
        return None

    angv = get('vehicle_angular_velocity')
    rsp = get('vehicle_rates_setpoint')
    mot = get('actuator_motors')
    thr = get('vehicle_thrust_setpoint')
    lpos = get('vehicle_local_position')
    att = get('vehicle_attitude')
    if any(x is None for x in (angv, rsp, mot, thr, lpos)):
        return {'error': 'ULog 缺少关键主题'}

    # ULog 时间戳直接对应 PX4 sim_time（usec）
    ta = angv['timestamp'] * 1e-6
    tr = rsp['timestamp'] * 1e-6
    tm = mot['timestamp'] * 1e-6
    tth = thr['timestamp'] * 1e-6
    tl = lpos['timestamp'] * 1e-6

    p = u.initial_parameters
    param_keys = [
        'THR_MDL_FAC', 'MPC_THR_HOVER', 'MPC_THR_MIN', 'MC_AIRMODE',
        'MC_ROLL_P', 'MC_PITCH_P', 'MC_YAW_P',
        'MC_ROLLRATE_K', 'MC_ROLLRATE_P', 'MC_ROLLRATE_I', 'MC_ROLLRATE_D',
        'MC_PITCHRATE_K', 'MC_PITCHRATE_P', 'MC_PITCHRATE_I', 'MC_PITCHRATE_D',
        'MC_YAWRATE_K', 'MC_YAWRATE_P', 'MC_YAWRATE_I', 'MC_YAWRATE_D',
        'IMU_GYRO_CUTOFF', 'IMU_DGYRO_CUTOFF', 'IMU_ACCEL_CUTOFF', 'MC_YAW_TQ_CUTOFF',
    ]
    params_recorded = {k: (None if k not in p else round(float(p[k]), 5)) for k in param_keys}

    def slice_stats(t0: float, t1: float) -> dict:
        ma = (ta >= t0) & (ta <= t1)
        mm = (tm >= t0) & (tm <= t1)
        mth = (tth >= t0) & (tth <= t1)
        ml = (tl >= t0) & (tl <= t1)
        if np.sum(ma) < 8:
            return {'samples': int(np.sum(ma))}
        dt = float(np.median(np.diff(ta[ma])))
        axes_map = (('roll', 0), ('pitch', 1), ('yaw', 2))
        rms = {}
        max_e = {}
        fft = {}
        for ax, idx in axes_map:
            sp = np.interp(ta[ma], tr, rsp[ax])
            err = angv[f'xyz[{idx}]'][ma] - sp
            rms[ax] = round(float(np.sqrt(np.mean(err ** 2))), 4)
            max_e[ax] = round(float(np.max(np.abs(err))), 4)
            pf, pm = _fft_peak_band(err, dt)
            fft[ax] = {'freq_hz': round(pf, 2), 'amp_rps': round(pm, 4)}
        out = {
            't_start_s': round(t0, 3),
            't_end_s': round(t1, 3),
            'rms_err_rps': rms,
            'max_err_rps': max_e,
            'fft_4_10hz': fft,
        }
        if np.any(mm):
            m_all = np.vstack([mot[f'control[{i}]'][mm] for i in range(4)])
            out['zero_clip_pct'] = round(float(np.mean(np.any(m_all <= 0.001, axis=0)) * 100.0), 2)
            out['two_plus_zero_clip_pct'] = round(float(np.mean(np.sum(m_all <= 0.001, axis=0) >= 2) * 100.0), 2)
            out['max_clip_pct'] = round(float(np.mean(np.any(m_all >= 0.999, axis=0)) * 100.0), 2)
            out['motor_min'] = round(float(m_all.min()), 4)
            out['motor_max'] = round(float(m_all.max()), 4)
        if np.any(mth):
            th = -thr['xyz[2]'][mth]
            out['thrust_min'] = round(float(th.min()), 4)
            out['thrust_max'] = round(float(th.max()), 4)
        if np.any(ml):
            alt = -lpos['z'][ml]
            spd = np.sqrt(lpos['vx'][ml] ** 2 + lpos['vy'][ml] ** 2 + lpos['vz'][ml] ** 2)
            out['alt_min_m'] = round(float(alt.min()), 2)
            out['alt_max_m'] = round(float(alt.max()), 2)
            out['speed_max_mps'] = round(float(spd.max()), 2)
        return out

    stages = {}
    steps = {}
    for w in stage_windows:
        name = w['name']
        t0, t1 = float(w['start_s']), float(w['end_s'])
        stages[name] = slice_stats(t0, t1)
        if w.get('mode') == 'doublet':
            spec = w['spec']
            ax = spec['axis']
            idx = {'roll': 0, 'pitch': 1, 'yaw': 2}[ax]
            ma = (ta >= t0) & (ta <= t1)
            if np.sum(ma) >= 10:
                idx_sp = np.clip(np.searchsorted(tr, ta[ma], side='right') - 1, 0, len(tr) - 1)
                sp = rsp[ax][idx_sp]
                deadband = 0.35 if ax == 'yaw' else 0.15
                steps[name] = _step_metrics(ta[ma], sp, angv[f'xyz[{idx}]'][ma], spec['amp'], spec['half_t'], settle_deadband_s=deadband)

    # 汇总阶段 B（六个阶跃段）平均跟踪误差与最大超调
    step_names = [n for n in ('roll_step_1p5', 'roll_step_2p5', 'pitch_step_1p5', 'pitch_step_2p5', 'yaw_step_1p5', 'yaw_step_2p0') if n in steps]
    rp_steps = [steps[n] for n in step_names if n.startswith(('roll_', 'pitch_'))]
    y_steps = [steps[n] for n in step_names if n.startswith('yaw_')]

    hover = stages.get('hover_settle', {})
    low_thr = stages.get('low_thrust_stress', {})
    hi_spd = stages.get('high_speed_maneuver', {})
    hi_acc = stages.get('high_speed_accel', {})

    hover_fft_max = max((hover.get('fft_4_10hz', {}).get(ax, {}).get('amp_rps', 99.0) for ax in ('roll', 'pitch', 'yaw')), default=99.0)
    rp_rms_mean = float(np.mean([s['rms_err_rps'] for s in rp_steps])) if rp_steps else 99.0
    rp_settled_mean = float(np.mean([s['settled_rms_err_rps'] for s in rp_steps])) if rp_steps else 99.0
    y_rms_mean = float(np.mean([s['rms_err_rps'] for s in y_steps])) if y_steps else 99.0
    y_settled_mean = float(np.mean([s['settled_rms_err_rps'] for s in y_steps])) if y_steps else 99.0
    rp_overshoot_max = float(max((s['overshoot_pct'] for s in rp_steps if s.get('overshoot_pct') is not None), default=999.0))
    y_overshoot_max = float(max((s['overshoot_pct'] for s in y_steps if s.get('overshoot_pct') is not None), default=999.0))
    rp_rise_max = float(max((s['rise_time_10_90_ms'] for s in rp_steps if s.get('rise_time_10_90_ms') is not None), default=999.0))
    low_thr_zero_clip = float(low_thr.get('zero_clip_pct', 100.0))
    low_thr_two_plus_clip = float(low_thr.get('two_plus_zero_clip_pct', 100.0))
    max_dash_speed = max(float(hi_acc.get('speed_max_mps', 0.0)), float(hi_spd.get('speed_max_mps', 0.0)))
    hi_fft_max = max((hi_spd.get('fft_4_10hz', {}).get(ax, {}).get('amp_rps', 99.0) for ax in ('roll', 'pitch')), default=99.0)

    # 高速大推力段稳态误差（剔除跳变沿后 150ms）
    hi_settled_rp = 99.0
    w_hi = next((w for w in stage_windows if w['name'] == 'high_speed_maneuver'), None)
    if w_hi is not None:
        m_hi = (ta >= float(w_hi['start_s'])) & (ta <= float(w_hi['end_s']))
        if np.sum(m_hi) >= 10:
            t_rel = ta[m_hi] - float(w_hi['start_s'])
            sm = np.ones_like(t_rel, dtype=bool)
            for ed in (0.0, 0.35, 1.05):
                sm &= ~((t_rel >= ed) & (t_rel < ed + 0.15))
            if np.any(sm):
                errs = []
                for ax, idx in (('roll', 0), ('pitch', 1)):
                    sp_i = np.interp(ta[m_hi], tr, rsp[ax])
                    errs.append(float(np.sqrt(np.mean((angv[f'xyz[{idx}]'][m_hi][sm] - sp_i[sm]) ** 2))))
                hi_settled_rp = max(errs)

    gates = {
        'hover_fft_lt_0p02': hover_fft_max < 0.02,
        'rp_settled_rms_lt_0p25': rp_settled_mean < 0.25,
        'rp_step_overshoot_lt_20pct': rp_overshoot_max < 20.0,
        'rp_step_rise_lt_180ms': rp_rise_max < 180.0,
        'yaw_step_overshoot_lt_25pct': y_overshoot_max < 25.0,
        'low_thr_two_plus_clip_lt_5pct': low_thr_two_plus_clip < 5.0,
        'high_speed_gt_20mps': max_dash_speed >= 20.0,
        'high_speed_settled_rp_lt_0p30': hi_settled_rp < 0.30,
    }

    return {
        'ulg_file': str(ulg_path),
        'params': params_recorded,
        'headline': {
            'hover_fft_4_10hz_max_rps': round(hover_fft_max, 4),
            'rp_step_rms_mean_rps': round(rp_rms_mean, 4),
            'rp_settled_rms_mean_rps': round(rp_settled_mean, 4),
            'rp_step_overshoot_max_pct': round(rp_overshoot_max, 2),
            'rp_step_rise_max_ms': round(rp_rise_max, 1),
            'yaw_step_rms_mean_rps': round(y_rms_mean, 4),
            'yaw_settled_rms_mean_rps': round(y_settled_mean, 4),
            'yaw_step_overshoot_max_pct': round(y_overshoot_max, 2),
            'low_thrust_zero_clip_pct': round(low_thr_zero_clip, 2),
            'low_thrust_two_plus_clip_pct': round(low_thr_two_plus_clip, 2),
            'low_thrust_rms_err': low_thr.get('rms_err_rps'),
            'high_speed_max_mps': round(max_dash_speed, 2),
            'high_speed_settled_rp_rms_rps': round(hi_settled_rp, 4),
            'high_speed_rp_fft_max_rps': round(hi_fft_max, 4),
        },
        'gates': gates,
        'steps': steps,
        'stages': stages,
    }


def execute(args):
    # 复用 run_closed_loop 的严格预检
    base_args = argparse.Namespace(
        library=args.library,
        config=args.config,
        backend=None,
        driver=None,
        environment_plugin=None,
        gimbal_plugin=None,
        name=args.name,
        count=1,
        step=args.step,
        duration=12.,
        wall_timeout=args.wall_timeout,
        height=args.height,
        port_base=args.port_base,
        flight=True,
        management_check=False,
        hover_seconds=5.,
    )
    config, paths, metadata, workspace = base.preflight(base_args)

    token = uuid.uuid4().hex
    run = RUNTIME / '_local/closed_loop' / args.name
    run.mkdir(parents=True, exist_ok=False)
    registry = Registry(run, token, 'cj_rate_eval_' + token, timeout_s=2.)
    monitor = None
    stage_windows: list[dict] = []
    report = {
        'status': 'failed',
        'name': args.name,
        'overrides': dict(args.params),
        'model': metadata,
        'command_history': [],
    }
    write_json(run / 'run.json', report)
    wall_start = time.monotonic()
    commands = 0
    phase = 'prepare'
    stamp = 0.0

    def expired(_sig, _frame):
        raise TimeoutError('评估探针超过墙钟硬上限')

    previous_alarm = signal.signal(signal.SIGALRM, expired)
    signal.setitimer(signal.ITIMER_REAL, args.wall_timeout)
    try:
        # 扩展平地地形网格至 ±2000m，避免 30m/s 高速冲刺越出默认 ±100m 边界
        orig_dae = base.DAE
        base.DAE = orig_dae.replace('-100 -100 0 100 -100 0 100 100 0 -100 100 0',
                                    '-2000 -2000 0 2000 -2000 0 2000 2000 0 -2000 2000 0')
        try:
            world, airframe, generated = base.prepare(base_args, config, paths, registry)
        finally:
            base.DAE = orig_dae
        # 仅对本次探针副本注入：无遥控器 Offboard 许可、20m 起飞高度与用户指定参数覆盖
        with airframe.open('a', encoding='utf-8') as stream:
            stream.write('\n# rate_eval 探针专用运行覆盖（不改仓库默认）\n')
            stream.write('param set COM_RCL_EXCEPT 7\n')
            stream.write('param set COM_OF_LOSS_T 1.0\n')
            stream.write('param set MIS_TAKEOFF_ALT 20.0\n')
            for k, v in args.params:
                stream.write(f'param set {k} {v}\n')

        t_hover = read_airframe_param(airframe, 'MPC_THR_HOVER', 0.137)
        t_min = read_airframe_param(airframe, 'MPC_THR_MIN', 0.06)
        report['effective_thr_hover'] = t_hover
        report['effective_thr_min'] = t_min

        # 提升探针专属遥测流频率以便 Offboard 闭环回平
        (run / 'etc/init.d-posix/px4-rc.mavlink').write_text('''#!/bin/sh
mavlink start -x -u "${CJ_PROBE_MAV_LOCAL}" -r 4000000 -f -m onboard -o "${CJ_PROBE_MAV_REMOTE}" -t 127.0.0.1
mavlink stream -r 10 -s EXTENDED_SYS_STATE -u "${CJ_PROBE_MAV_LOCAL}"
mavlink stream -r 50 -s LOCAL_POSITION_NED -u "${CJ_PROBE_MAV_LOCAL}"
mavlink stream -r 50 -s ATTITUDE -u "${CJ_PROBE_MAV_LOCAL}"
''', encoding='utf-8')

        env = dict(
            os.environ,
            GZ_PARTITION=registry.data['partition'],
            GZ_IP='127.0.0.1',
            GZ_SIM_SYSTEM_PLUGIN_PATH=os.pathsep.join(map(str, {paths['driver'].parent, paths['environment'].parent, paths['gimbal'].parent})),
            GZ_SIM_PHYSICS_ENGINE_PATH=str(paths['backend'].parent),
            GZ_SIM_RESOURCE_PATH=os.pathsep.join([str(p.parent) for p in generated] + [str(paths['assets_root'] / p) for p in ('assembledmodels', 'models/vehicles', 'models/gimbals')]),
            LD_LIBRARY_PATH=str(paths['driver'].parent) + os.pathsep + os.environ.get('LD_LIBRARY_PATH', ''),
        )
        (run / 'server.config').write_text('<server_config><plugins/></server_config>\n')
        env['GZ_SIM_SERVER_CONFIG_PATH'] = str(run / 'server.config')

        startup = min(config.getfloat('runtime', 'startup_timeout_s'), args.wall_timeout / 2)
        monitor = EvalMonitor(args.port_base + 2000, run / 'mavlink_1.jsonl', 28)
        registry.spawn('worker_1', [sys.executable, '-B', RUNTIME / 'cj_worker.py', '--instance-config', run / 'instance_1.ini'], env)
        registry.wait_file(run / 'worker_1.ready.json', startup)

        rootfs = run / 'rootfs_27'
        rootfs.mkdir()
        pxenv = dict(
            env,
            PX4_SIMULATOR='simulink',
            PX4_SIM_MODEL='gz_rocket_aisheng_d75',
            PX4_SYS_AUTOSTART=airframe.name.split('_', 1)[0],
            PX4_CJ_UDP_PORT=str(args.port_base),
            CJ_PROBE_MAV_LOCAL=str(args.port_base + 2000),
            CJ_PROBE_MAV_REMOTE=str(args.port_base + 2001),
        )
        registry.spawn('px4_1', [paths['px4_bin'], '-d', run / 'etc', '-i', '27', '-w', rootfs], pxenv)
        registry.spawn('gazebo', ['gz', 'sim', '-s', '-r', '--headless-rendering', '-v2', run / 'world.sdf'], env)
        registry.wait_file(run / 'observer_1.json', startup)
        registry.wait_log('px4_1', 'Startup script returned successfully', startup)

        def command(module: str, *words: str, timeout_s: float = 5.):
            nonlocal commands
            record = next(p for p in registry.data['processes'] if p['name'] == 'px4_1')
            if not identity_matches(record, token):
                raise RuntimeError('PX4 进程身份失效')
            commands += 1
            name = f'command_{commands}_{module}'
            event = {'phase': phase, 'sim_time_s': stamp, 'module': module, 'arguments': list(words)}
            report['command_history'].append(event)
            registry.run(name, [paths['px4_bin'].parent / ('px4-' + module), '--instance', '27', *words], timeout_s=timeout_s, env=env)
            return run / 'logs' / f'{name}.log'

        def check_ready():
            snap = {'topics': {}}
            for topic in ('vehicle_status', 'vehicle_local_position'):
                log = command('listener', topic, '-n', '1', timeout_s=2)
                snap['topics'][topic] = {'fields': base.listener_fields(log.read_text(errors='replace'))}
            return base.flight_readiness(snap)['ready']

        schedule = build_offboard_schedule(t_hover, t_min)
        sched_idx = 0
        sched_stage_start = 0.0
        last_offboard_send_sim = -1.0

        phase = 'settle'
        phase_start = None
        ground_z = None
        next_ready_check = 0.0
        offboard_pre_start = None
        min_airborne_alt = 999.0

        while True:
            registry.ensure_alive()
            if time.monotonic() - wall_start > args.wall_timeout:
                raise TimeoutError('评估探针超过墙钟上限')
            monitor.poll()
            obs = json.loads((run / 'observer_1.json').read_text())
            stamp = float(obs['sim_time'])
            z = float(obs['root']['pose']['position'][2])
            if phase_start is None:
                phase_start = stamp

            if phase == 'settle':
                if stamp >= next_ready_check:
                    if check_ready():
                        ground_z = z
                        command('commander', 'arm')
                        phase = 'arm'
                        phase_start = stamp
                    next_ready_check = stamp + 1.5
                if stamp - phase_start > 35.0:
                    raise TimeoutError('等待起飞就绪超时')

            elif phase == 'arm':
                if monitor.armed:
                    command('commander', 'takeoff')
                    phase = 'takeoff'
                    phase_start = stamp
                    stage_windows.append({'name': 'takeoff', 'start_s': stamp, 'end_s': stamp, 'mode': 'px4'})
                elif stamp - phase_start > 6.0:
                    raise RuntimeError('解锁超时')

            elif phase == 'takeoff':
                if z - ground_z >= 18.5 or (stamp - phase_start > 14.0 and z - ground_z >= 8.0):
                    stage_windows[-1]['end_s'] = stamp
                    command('commander', 'mode', 'auto:loiter')
                    phase = 'hover_settle'
                    phase_start = stamp
                    stage_windows.append({'name': 'hover_settle', 'start_s': stamp, 'end_s': stamp, 'mode': 'px4'})
                elif stamp - phase_start > 25.0:
                    raise TimeoutError('起飞爬升超时')

            elif phase == 'hover_settle':
                min_airborne_alt = min(min_airborne_alt, z - ground_z)
                # 先让 loiter 稳定 4.0s，最后 0.8s 预发送 Offboard 心跳帧
                if stamp - phase_start >= 3.2:
                    if stamp - last_offboard_send_sim >= 0.018:
                        monitor.send_body_rate(stamp, 0.0, 0.0, 0.0, t_hover)
                        last_offboard_send_sim = stamp
                if stamp - phase_start >= 4.0:
                    stage_windows[-1]['end_s'] = stamp
                    command('commander', 'mode', 'offboard')
                    phase = 'offboard'
                    phase_start = stamp
                    sched_idx = 0
                    sched_stage_start = stamp
                    sname, _, smode, sspec = schedule[0]
                    stage_windows.append({'name': sname, 'start_s': stamp, 'end_s': stamp, 'mode': smode, 'spec': sspec})

            elif phase == 'offboard':
                min_airborne_alt = min(min_airborne_alt, z - ground_z)
                if z - ground_z < 1.5:
                    raise RuntimeError(f'Offboard 阶段坠地/高度过低：z={z - ground_z:.2f}m，stage={schedule[sched_idx][0]}')
                sname, sdur, smode, sspec = schedule[sched_idx]
                tau = stamp - sched_stage_start
                if tau >= sdur:
                    stage_windows[-1]['end_s'] = stamp
                    sched_idx += 1
                    if sched_idx >= len(schedule):
                        command('commander', 'mode', 'auto:loiter')
                        phase = 'post_loiter'
                        phase_start = stamp
                        stage_windows.append({'name': 'post_loiter', 'start_s': stamp, 'end_s': stamp, 'mode': 'px4'})
                        continue
                    sched_stage_start = stamp
                    sname, sdur, smode, sspec = schedule[sched_idx]
                    tau = 0.0
                    stage_windows.append({'name': sname, 'start_s': stamp, 'end_s': stamp, 'mode': smode, 'spec': sspec})
                if stamp - last_offboard_send_sim >= 0.018:
                    p_sp, q_sp, r_sp, th_sp = compute_offboard_cmd(smode, sspec, tau, monitor, t_hover, t_min)
                    monitor.send_body_rate(stamp, p_sp, q_sp, r_sp, th_sp)
                    last_offboard_send_sim = stamp

            elif phase == 'post_loiter':
                if stamp - phase_start >= 3.0:
                    stage_windows[-1]['end_s'] = stamp
                    command('commander', 'land')
                    phase = 'land'
                    phase_start = stamp
                    stage_windows.append({'name': 'land', 'start_s': stamp, 'end_s': stamp, 'mode': 'px4'})

            elif phase == 'land':
                if monitor.landed == 1 and monitor.armed is False:
                    stage_windows[-1]['end_s'] = stamp
                    report['flight'] = {
                        'ground_z': round(ground_z, 3),
                        'min_airborne_alt_m': round(min_airborne_alt, 2),
                        'landed': True,
                        'disarmed': True,
                        'sim_time_s': round(stamp, 2),
                    }
                    break
                if stamp - phase_start > 90.0:
                    raise TimeoutError('自动降落超时')

            time.sleep(0.008)

        report['status'] = 'completed'
        report['sim_time_s'] = round(stamp, 3)
    except BaseException as error:
        report.update(status='failed', error=str(error), failure_phase=phase, failure_sim_time_s=round(stamp, 3))
        if stage_windows:
            stage_windows[-1]['end_s'] = stamp
        raise
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous_alarm)
        if monitor is not None:
            monitor.close()
        report['cleanup'] = registry.close(report['status'], report.get('error'))
        write_json(run / 'stage_windows.json', stage_windows)

        # 自动解析 ULog（即使飞行失败也尽量分析失败现场）
        ulgs = sorted(glob.glob(str(run / 'rootfs_27/log/*/*.ulg')))
        if ulgs:
            try:
                summary = analyze_ulg(Path(ulgs[-1]), stage_windows)
                summary['flight_status'] = report['status']
                summary['flight_error'] = report.get('error')
                summary['landed_and_disarmed'] = bool(report.get('flight', {}).get('disarmed'))
                write_json(run / 'eval_summary.json', summary)
                report['eval_headline'] = summary.get('headline')
                report['eval_gates'] = summary.get('gates')
            except Exception as exc:
                report['eval_error'] = str(exc)

        report['wall_seconds'] = round(time.monotonic() - wall_start, 2)
        write_json(run / 'run.json', report)
        print(json.dumps({
            'run': str(run),
            'status': report['status'],
            'error': report.get('error'),
            'headline': report.get('eval_headline'),
            'gates': report.get('eval_gates'),
        }, ensure_ascii=False), flush=True)
    return 0 if report['status'] == 'completed' else 1


def main(argv=None):
    args = build_parser().parse_args(argv)
    def interrupted(_sig, _frame):
        raise KeyboardInterrupt('收到停止信号')
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGINT, interrupted)
    try:
        return execute(args)
    except (Exception, KeyboardInterrupt) as error:
        print('评估探针失败：' + str(error), file=sys.stderr)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
