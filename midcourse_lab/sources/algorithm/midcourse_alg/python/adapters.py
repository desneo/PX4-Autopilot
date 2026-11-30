# -*- coding: utf-8 -*-
"""midcourse_alg Python 适配壳（仿真/机载契约形态的唯一适配层）。

cpp_kernel.py 按路径预注册 midcourse_alg_cpp 扩展到 sys.modules 后加载
本模块；外部一律从 cpp_kernel 导入本模块导出的类，不直接 import 本文件。

职责：
- 帧转换：仿真 z-up 直角系 <-> 库内 NED（down 正），ned = [x, y, -z]；
- 字段映射：仿真侧 kwargs -> GuidanceConfig（Basket/Planner/Vehicle 配置）；
- 档位映射：库输出轨迹参考速度 ref_vel（NED）作为速度档平台 setpoint；
  到达规划交班点后进入跟随段，真正末端接管由外部确认接口通知本库。

坐标约定（与 fullchain 一致）：
- 仿真世界系 z-up：x=北, y=东, z=上；ned = [x, y, -z]
- IMM 估计与 Guidance 全链在 NED 帧工作

保真度缺口（V0 记录，后续按需要补齐）：
- uplink 无 GeoPoint 报文往返（库绑定未暴露 ned_to_geo/geo_to_ned），
  直接 z-up -> NED 翻帧；数据链形态差异不影响 Guidance 本身被验证
- Guidance 内 Basket 判据依赖 VehicleConfig，须与仿真平台能力一致
  （max_speed 默认 69.4 与 MultirotorParams.v_max 对齐；max_accel 库侧
  10 比平台 20 紧，规划偏保守，属安全方向）
"""
from __future__ import annotations

import numpy as np

import midcourse_alg_cpp as _cpp          # 由 cpp_kernel 预注册；勿直接运行本文件

_ZUP2NED = np.array([1.0, 1.0, -1.0])


def _zup_to_ned(v) -> np.ndarray:
    return _ZUP2NED * np.asarray(v, dtype=float)


class CppIMMFilter:
    """IMM 交互多模型估计器（midcourse_alg 版）仿真侧包装。

    用法与纯 Python 黄金参考一致：initialize(首量测) 后逐拍 step(z)，
    z=None 表示丢包（纯预测外推）。属性 pos/vel/accel/mode_probs 返回
    numpy 数组（NED 位置 / NED 速度 / 加速度 / 模型概率）。
    批量初始化用 initialize_history(hist)：攒 N 帧 (t_ms, pos) 一次
    喂入，直接估出初始速度/加速度，省掉单点初始化的收敛期。

    models/trans_prob 可选调参（onboard 旧版绑定未暴露，已废弃）：
        models=[('CV', 'CV', 1.0), ('CA', 'CA', 200.0), ...]
        trans_prob=[9 个概率，3x3 行主序]
    fuse_prob_floor：融合概率截尾（None=用库默认，当前 0.1；
        显式 0=不截尾），见库 Config 注释
    """

    def __init__(self, dt: float = 0.1, meas_sigma: float = 30.0,
                 models=None, trans_prob=None, fuse_prob_floor=None):
        cfg = _cpp.ImmConfig()
        cfg.dt = float(dt)
        cfg.meas_sigma = float(meas_sigma)
        if models is not None:
            specs = []
            for name, dyn, q in models:
                spec = _cpp.ImmModelSpec()
                spec.name = str(name)
                spec.dyn = _cpp.DynModel.CV if dyn == 'CV' \
                    else _cpp.DynModel.CA
                spec.q = float(q)
                specs.append(spec)
            cfg.models = specs
        if trans_prob is not None:
            cfg.trans_prob = [float(p) for p in trans_prob]
        if fuse_prob_floor is not None:
            # None = 用库默认值（当前 0.1），显式传 0.0 可关截尾
            cfg.fuse_prob_floor = float(fuse_prob_floor)
        self._f = _cpp.IMMFilter(cfg)

    def initialize(self, z) -> None:
        self._f.initialize(list(np.asarray(z, dtype=float)))

    def initialize_history(self, hist) -> None:
        """批量初始化：hist = [(t_ms, pos_ned), ...] 时间戳+量测对。

        每轴二次多项式（常加速度）最小二乘，在最新量测时刻估出
        位置/速度/加速度；量测间隔中位数设定滤波 dt。少于 3 帧
        退化为单点 initialize（速度=0）。
        """
        ms = [_cpp.TimedMeas(float(t_ms), list(np.asarray(pos, dtype=float)))
              for t_ms, pos in hist]
        self._f.initializeHistory(ms)

    def set_dt(self, dt: float) -> None:
        """显式设置后续 step 的调用周期，与历史量测间隔解耦。"""
        self._f.set_dt(float(dt))

    def step(self, z) -> tuple[np.ndarray, np.ndarray]:
        """推进一拍，返回融合状态 (9,) 与协方差 (9,9)。

        C++ step 本身无返回值；在适配层统一读取状态和协方差，保持与
        纯 Python 黄金参考及 L1 NEES 统计调用方一致。
        """
        # 绑定层 Vec3i 不接受 None：丢包拍传零向量 + has_z=False
        if z is None:
            self._f.step([0.0, 0.0, 0.0], False)
        else:
            self._f.step(list(np.asarray(z, dtype=float)), True)
        x = np.concatenate((self.pos, self.vel, self.accel))
        return x, self.fused_cov

    @property
    def pos(self) -> np.ndarray:
        return np.asarray(self._f.pos(), dtype=float)

    @property
    def vel(self) -> np.ndarray:
        return np.asarray(self._f.vel(), dtype=float)

    @property
    def accel(self) -> np.ndarray:
        return np.asarray(self._f.accel(), dtype=float)

    @property
    def mode_probs(self) -> np.ndarray:
        return np.asarray(self._f.mode_probs(), dtype=float)

    @property
    def fused_cov(self) -> np.ndarray:
        """融合协方差（9x9，NED，[pos(3) vel(3) accel(3)] 排序）。"""
        return np.asarray(self._f.fused_cov(), dtype=float).reshape(9, 9)

    def predicted_pos_sigma(self, t_ahead: float) -> float:
        """t_ahead 秒后位置预测的不确定度半径 m（CV 传播近似：

        σ² = tr(P_pos) + t²·tr(P_vel)，忽略位置-速度交叉项。
        用于"预测交班点可信度"门控——估计早期 σ_vel 大，
        长时间外推后 σ_pred 可达公里级，此时不应启动/刷新规划。
        """
        P = self.fused_cov
        var = float(np.trace(P[0:3, 0:3])
                    + t_ahead * t_ahead * np.trace(P[3:6, 3:6]))
        return float(np.sqrt(max(var, 0.0)))


class CppPlannedGuidancePlugin:
    """规划式中制导（midcourse_alg Guidance）契约插件形态仿真侧包装。

    构造: CppPlannedGuidancePlugin(update_dt_s=<制导周期>, **配置覆盖)
    配置覆盖关键字（缺省取 GuidanceConfig 默认值）：
        planner_t_max         —— t_h 扫描上限 s（默认 300）
        t_scan_step           —— t_h 扫描步长 s（默认 1.0）
        use_cost_search       —— False=遇可行即停 / True=全评取代价最优
        speed_ratio           —— 交接速度比（默认 1.05）
        sigma_dot_max_deg_s   —— 视线角速率上限（默认 5）
        r_capture_min/max_m   —— 交接距离窗（默认 50/1000）
        r_capture_nominal_m   —— 标称交接距离（显式设置时优先）
        capture_discount      —— 未设标称距离时的取点折扣（默认 0.7）
        half_fov_deg          —— 导引头半视场（默认 10）
        min_altitude_m        —— 交接点最低离地高度（默认 50）
        max_speed / max_climb_speed / max_descent_speed / max_accel_m_s2
                              —— VehicleConfig 平台包线（默认 69.4/5/5/10）
        tol_pos_m             —— 到达交班点容差（默认 5，速度档平台
                                跟踪有残差时可放宽，如 30）

    - uplink(z): 仿真 z-up 量测 -> NED（IMM 输入帧；V0 无 GeoPoint 往返）
    - command(t, est_pos, est_vel, est_accel, m_pos, m_vel):
        est_*: IMM 估计（NED，est_accel 暂不进 Guidance）
        est_valid/est_age_s: 状态可用性/距最近真实量测的龄期（秒）
        m_*:   本机状态（契约 NED；调用侧 fullchain 已做 z-up→NED 翻帧，
               本壳不再翻转）
        返回 {'velocity': np[3] NED 速度指令, 'acceleration': np[3] NED
              加速度前馈, 'aux': {...}}
    - 末端确认：planned 模式默认由外部 notify_handover_confirmed() 通知，
      本对象锁存 terminal_confirmed；到达规划交班点仅表示进入跟随段
    - follow_gain_k：跟随段位置修正增益（默认 0.15 1/s），kwargs 可覆盖；
      跟随段不设置超时
    """

    output_fields = frozenset({'velocity', 'acceleration'})

    def __init__(self, update_dt_s: float, **kwargs):
        self._update_dt_s = float(update_dt_s)

        cfg = _cpp.GuidanceConfig()
        b = cfg.basket
        b.half_fov_deg = float(kwargs.get('half_fov_deg', 10.0))
        b.r_capture_min = float(kwargs.get('r_capture_min_m', 50.0))
        b.r_capture_max = float(kwargs.get('r_capture_max_m', 1000.0))
        b.r_capture_nominal = float(kwargs.get('r_capture_nominal_m', -1.0))
        b.capture_discount = float(kwargs.get('capture_discount', 0.7))
        b.sigma_dot_max_deg_s = float(kwargs.get('sigma_dot_max_deg_s', 5.0))
        b.speed_ratio = float(kwargs.get('speed_ratio', 1.05))
        b.min_altitude_m = float(kwargs.get('min_altitude_m', 50.0))
        b.tol_pos_m = float(kwargs.get('tol_pos_m', 5.0))
        b.tol_vel_m = float(kwargs.get('tol_vel_m', 20.0))
        b.tol_accel_m_s2 = float(kwargs.get('tol_accel_m_s2', 5.0))
        b.replan_shift_ratio = float(kwargs.get('replan_shift_ratio', 0.05))
        b.replan_shift_min_m = float(kwargs.get('replan_shift_min_m', 30.0))
        v = cfg.vehicle
        v.max_speed = float(kwargs.get('max_speed', 69.4))
        v.max_climb = float(kwargs.get('max_climb_speed', 5.0))
        v.max_descent = float(kwargs.get('max_descent_speed', 5.0))
        v.max_accel = float(kwargs.get('max_accel_m_s2', 10.0))
        # planner_t_max 已随 t_pred_max 移除：搜索上界由追及窗 600 s 硬钳位
        # 决定，Planner 不再拒绝长时长轨迹（仅拒 T ≤ 0）。
        cfg.planner.min_altitude_m = float(kwargs.get('min_altitude_m', 0.0))
        cfg.t_scan_step = float(kwargs.get('t_scan_step', 1.0))
        cfg.use_cost_search = bool(kwargs.get('use_cost_search', False))
        cfg.target_invalid_grace_s = float(kwargs.get('target_invalid_grace_s', 0.5))
        # 重规划只改冻结窗之后的远端段；近端继续执行旧轨迹，避免参考状态跳变。
        cfg.replan_stitch_s = float(kwargs.get('replan_stitch_s', 2.5))
        # 失败退避冷却上限 s：连续失败按 min×2^n 拉长重试间隔，封顶本值。
        cfg.replan_max_interval = float(kwargs.get('replan_max_interval', 5.0))
        cfg.track_gain_k = float(kwargs.get('track_gain_k', 0.5))
        cfg.track_max_corr = float(kwargs.get('track_max_corr', 10.0))
        cfg.recovery_gain_k = float(kwargs.get('recovery_gain_k', 1.0))
        cfg.recovery_margin_m = float(kwargs.get('recovery_margin_m', 2.0))
        cfg.recovery_exit_hold_s = float(kwargs.get('recovery_exit_hold_s', 0.5))
        cfg.follow_gain_k = float(kwargs.get('follow_gain_k', 0.15))
        cfg.follow_filter_a = float(kwargs.get('follow_filter_a', 0.3))
        # 跟随段目标速度低通时间常数 s（IMM 估计噪声不进 v_h，防视轴摇摆）
        cfg.follow_vel_tau_s = float(kwargs.get('follow_vel_tau_s', 1.0))
        cfg.confirm_boresight_deg = float(kwargs.get('confirm_boresight_deg', 5.0))
        cfg.confirm_rate_deg_s = float(kwargs.get('confirm_rate_deg_s', 5.0))
        cfg.confirm_hold_s = float(kwargs.get('confirm_hold_s', 2.0))
        # 库内末端确认开关：False=跟随至外部确认（仿真侧模拟末制导）
        cfg.enable_internal_terminal_confirmation = bool(kwargs.get(
            'enable_internal_terminal_confirmation', True))
        # 估计改善重规划比例（σ_pred 降至采纳时 × 该值以下 → 重规划）
        cfg.replan_improve_ratio = float(kwargs.get('replan_improve_ratio', 0.5))
        cfg.cost.w_time = float(kwargs.get('w_time', 1.0))
        cfg.cost.w_speed = float(kwargs.get('w_speed', 0.0))
        cfg.cost.w_accel = float(kwargs.get('w_accel', 0.0))
        cfg.basket = b

        self._g = _cpp.Guidance(cfg)
        self._terminal_confirmed = False
        self.eta_seconds = -1.0

    @property
    def terminal_confirmed(self) -> bool:
        return self._terminal_confirmed

    def notify_handover_confirmed(self) -> bool:
        """通知中制导：外部已完成末端接管确认，请退出跟随并锁存。"""
        accepted = self._g.notify_handover_confirmed()
        self._terminal_confirmed = self._terminal_confirmed or accepted
        return accepted

    def uplink(self, z):
        """仿真 z-up 位置量测 -> NED（IMM 输入帧）。"""
        return _zup_to_ned(z)

    def command(self, t, est_pos, est_vel, est_accel, m_pos, m_vel,
                est_sigmas=None, est_valid=True, est_age_s=0.0):
        del t                     # Guidance 内部自带时序，不用外部时标

        tgt = _cpp.TargetState()
        tgt.valid = bool(est_valid)
        tgt.age_s = float(est_age_s)
        tgt.pos = list(np.asarray(est_pos, dtype=float))
        tgt.vel = list(np.asarray(est_vel, dtype=float))
        # IMM 融合加速度（机动模型占优时非零）：Basket 按 CA 外推预测
        # 交班时刻的目标状态；匀速目标 accel≈0，退化为原线性外推
        tgt.accel = list(np.asarray(est_accel, dtype=float)) \
            if est_accel is not None else [0.0, 0.0, 0.0]
        # 估计不确定度（√tr(P_pos), √tr(P_vel)）：needReplan 抬高漂移
        # 阈值用——预测交班点不确定度之内的"漂移"不触发重规划
        if est_sigmas is not None:
            tgt.sigma_pos = float(est_sigmas[0])
            tgt.sigma_vel = float(est_sigmas[1])

        # 注意：fullchain 调用前已对 m_* 做过 z-up -> NED 翻帧
        # （_NED2ZUP * m_state），此处直接使用，不再二次翻转；
        # est_* 来自 IMM（uplink 翻帧后已是 NED），两者帧一致
        cur = _cpp.PlanState()
        cur.pos = [float(v) for v in np.asarray(m_pos, dtype=float)]
        cur.vel = [float(v) for v in np.asarray(m_vel, dtype=float)]

        out = self._g.update(cur, tgt, self._update_dt_s)
        self._terminal_confirmed = self._terminal_confirmed \
            or out.terminal_confirmed
        self.eta_seconds = out.eta_seconds
        return {'velocity': np.asarray(out.ref_vel, dtype=float),
                'acceleration': np.asarray(out.ref_accel, dtype=float),
                'aux': {'eta_seconds': out.eta_seconds,
                        'terminal_confirmed': out.terminal_confirmed,
                        # 跟随段标志：外部末端确认（仿真侧模拟末制导）的使能门
                        'following': bool(out.following),
                        # 初始高度恢复：此阶段不生成规划轨迹，供阶段诊断与绘图
                        'recovering': bool(out.recovering),
                        # 当前规划/跟随锚点：诊断轨迹到达误差与交班几何用。
                        'handover_pos': np.asarray(out.handover_point.pos, dtype=float),
                        'handover_vel': np.asarray(out.handover_point.vel, dtype=float),
                        # 末端确认判据实时值：目标视线与弹轴的偏离 /
                        # 弹轴角速率（detail.png "LOS 离轴角" 面板的视轴口径）
                        'off_boresight_deg': out.off_boresight_deg,
                        'body_rate_deg_s': out.body_rate_deg_s}}

    def planned_traj(self):
        """当前期望轨迹只读访问（调试用，仿真动画叠加用）。

        返回 (has_traj, replan_count, Trajectory)。replan_count 在
        Guidance 采纳新轨迹时递增，调用方据其变化刷新轨迹快照。
        """
        return self._g.has_traj(), self._g.replan_count(), \
            self._g.current_traj()
