# -*- coding: utf-8 -*-
"""midcourse_alg 扩展冒烟测试（骨架阶段）。

验证构建产物可加载、各模块可实例化、IMM（完整实现，复制自 midcourse）
行为正常；其余类为桩——只验证接口可用，不验证功能。

运行：python3 test/test_midcourse_alg.py
"""
import importlib.util
import sys
from pathlib import Path

import numpy as np

_BUILD = Path(__file__).resolve().parents[1] / 'build'


def _load():
    hits = sorted(_BUILD.glob('midcourse_alg_cpp*.so')) + \
           sorted(_BUILD.glob('midcourse_alg_cpp*.pyd'))
    if not hits:
        sys.exit(f'未找到构建产物（{_BUILD} 下无 midcourse_alg_cpp*.so/pyd）。'
                 '请先 cmake -S . -B build && cmake --build build')
    spec = importlib.util.spec_from_file_location('midcourse_alg_cpp', hits[0])
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_imm_matches_midcourse_behavior(hc):
    """IMM 为复制件：初始化 + 10 拍滤波后输出有限值、概率归一。"""
    imm = hc.IMMFilter(hc.ImmConfig())
    imm.initialize([1000.0, 0.0, -3000.0])
    for _ in range(10):
        imm.step([1000.0, 0.0, -3000.0], True)
    p = np.asarray(imm.pos())
    assert np.all(np.isfinite(p)), f'IMM 位置非有限值: {p}'
    probs = np.asarray(imm.mode_probs())
    assert abs(probs.sum() - 1.0) < 1e-9, f'模型概率不归一: {probs}'
    print(f'PASS IMM 复制件（pos={np.round(p, 1)}, '
          f'dominant={imm.dominant_model()}）')


def test_batch_initialize(hc):
    """批量初始化：20 帧 1 Hz 常速度合成轨迹，拟合出的速度应接近真值，
    初始化后 step（含丢包纯预测）照常工作。"""
    imm = hc.IMMFilter(hc.ImmConfig())
    v_true = np.array([120.0, -30.0, 0.5])
    p0 = np.array([5000.0, 1000.0, -3000.0])
    hist = []
    for k in range(20):
        t = 1000000.0 + k * 1000.0   # 1 Hz，t0 = 1000 s
        pos = p0 + v_true * k
        hist.append(hc.TimedMeas(t_ms=t,
                                 pos=[float(pos[0]), float(pos[1]),
                                      float(pos[2])]))
    imm.initializeHistory(hist)
    vel = np.asarray(imm.vel())
    assert np.allclose(vel, v_true, atol=1e-6), \
        f'拟合速度偏离真值: {vel} vs {v_true}'
    pos = np.asarray(imm.pos())
    assert np.allclose(pos, p0 + v_true * 19.0, atol=1e-6), \
        f'初始位置不在最新量测处: {pos}'

    # 与 step 兼容：有量测推进 5 拍 + 丢包纯预测 5 拍，输出保持有限
    z_last = (p0 + v_true * 19.0).tolist()
    for _ in range(5):
        imm.step(z_last, True)
    for _ in range(5):
        imm.step([0.0, 0.0, 0.0], False)
    p = np.asarray(imm.pos())
    assert np.all(np.isfinite(p)), f'step 后位置非有限值: {p}'
    probs = np.asarray(imm.mode_probs())
    assert abs(probs.sum() - 1.0) < 1e-9
    print(f'PASS 批量初始化（vel={np.round(vel, 2)}, 与 step 兼容）')


def test_stubs_instantiable(hc):
    """桩类可实例化、接口可调（功能实现后本用例保持不变）。"""
    basket = hc.Basket(hc.BasketConfig())
    hp = basket.compute(hc.TargetState(), 0.0)
    assert not hp.feasible  # 桩：恒不可行

    planner = hc.Planner(hc.PlannerConfig())
    traj = planner.plan(hc.PlanState(), hc.PlanState(), 1.0)
    s = traj.state_at(0.0)
    assert np.allclose(np.asarray(s.pos), 0.0)

    resolver = hc.AttitudeResolver(hc.VehicleConfig())
    cfg_v = hc.VehicleConfig()
    cmd = resolver.resolve([1.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    # 悬停推力 + 风阻补偿：|T| = sqrt((m·g)² + (k·|v|²)²)
    thrust_expect = np.hypot(cfg_v.mass * cfg_v.g0,
                             cfg_v.drag_k * 1.0 ** 2)
    assert abs(cmd.thrust - thrust_expect) < 1e-6

    corrector = hc.Corrector(hc.CorrectorConfig())
    dp = corrector.offset([0.0, 0.0, -1.0], [0.0, 0.0, -1.0], 0.0, 10.0)
    assert np.allclose(np.asarray(dp), 0.0)

    g = hc.Guidance(hc.GuidanceConfig())
    out = g.update(hc.PlanState(), hc.TargetState(), 0.1)
    assert not out.terminal_confirmed  # 桩：永不交班
    print('PASS 桩类接口冒烟（basket/planner/resolver/corrector/guidance）')


def _body_z(q):
    """由机体 -> NED 四元数取机体 z 轴在 NED 下的表示（旋转矩阵第三列）。"""
    w, x, y, z = q.w, q.x, q.y, q.z
    return np.array([2.0 * (x * z + w * y),
                     2.0 * (y * z - w * x),
                     1.0 - 2.0 * (x * x + y * y)])


def test_attitude_resolver(hc):
    """姿态反解：悬停、前倾、纯垂直段、倾角饱和、推力截断。"""
    cfg = hc.VehicleConfig()
    resolver = hc.AttitudeResolver(cfg)

    # 悬停：推力抵消重力，姿态为单位四元数（FRD，机体 z 轴朝下）
    cmd = resolver.resolve([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    assert abs(cmd.thrust - cfg.mass * cfg.g0) < 1e-6, cmd.thrust
    assert abs(cmd.q.w - 1.0) < 1e-9
    assert abs(cmd.q.x) < 1e-9 and abs(cmd.q.y) < 1e-9 and abs(cmd.q.z) < 1e-9

    # 前向加速：推力大于悬停值，机体 z 轴后倾（NED 下 x 分量为负）
    cmd = resolver.resolve([0.0, 0.0, 0.0], [5.0, 0.0, 0.0])
    assert cmd.thrust > cfg.mass * cfg.g0
    assert _body_z(cmd.q)[0] < -0.3, _body_z(cmd.q)

    # 纯垂直下降：水平参考退化，姿态仍为单位四元数、w >= 0、推力竖直
    cmd = resolver.resolve([0.0, 0.0, 3.0], [0.0, 0.0, 0.0])
    q = np.array([cmd.q.w, cmd.q.x, cmd.q.y, cmd.q.z])
    assert abs(np.linalg.norm(q) - 1.0) < 1e-9
    assert cmd.q.w >= 0.0
    assert abs(_body_z(cmd.q)[2] - 1.0) < 1e-9, _body_z(cmd.q)

    # 倾角饱和：侧向 20 m/s² 的倾角被压回 max_tilt
    cfg_tilt = hc.VehicleConfig()
    cfg_tilt.max_tilt_deg = 10.0
    cmd = hc.AttitudeResolver(cfg_tilt).resolve([0.0, 0.0, 0.0], [20.0, 0.0, 0.0])
    tilt = np.degrees(np.arccos(np.clip(_body_z(cmd.q)[2], -1.0, 1.0)))
    assert abs(tilt - 10.0) < 1e-6, tilt

    # 推力截断：需求超过 max_thrust 时等于上限
    cfg_cap = hc.VehicleConfig()
    cfg_cap.max_thrust = 300.0
    cmd = hc.AttitudeResolver(cfg_cap).resolve([0.0, 0.0, 0.0], [60.0, 0.0, 0.0])  # 60 m/s²×5 kg 需求 304 N > 300 上限
    assert abs(cmd.thrust - 300.0) < 1e-9, cmd.thrust

    print('PASS 姿态反解（悬停/前倾/纯垂直/倾角饱和/推力截断）')


def test_basket(hc):
    """交班点：默认生成、σ̇ 调 R / 调加速度、速度不可行、进区与同基准重规划。"""
    def tgt(pos, vel):
        t = hc.TargetState()
        t.pos, t.vel = list(pos), list(vel)
        t.valid = True
        return t

    cfg = hc.BasketConfig()
    cfg.vehicle.drag_k = 0.02   # 固定温和阻力：判据数值用例与 drag 取值
                                # 无关，取小值避免默认 drag_k 变动干扰
    basket = hc.Basket(cfg)
    t_h = 0.0  # t_h = 0：预测位置 = 当前位置，几何断言保持简单

    # 默认：v_h = 1.05·v_t、a_h = 0、R = 0.7×1000 = 700，目标沿弹轴
    t = tgt((5000.0, 0.0, -3000.0), (50.0, 0.0, 0.0))
    hp, diag = basket.compute_with_diag(t, t_h)
    hp_def = hp  # 默认候选的交班点，后面外推断言的基准
    assert hp.feasible, diag.reason
    assert np.allclose(np.asarray(hp.vel), 1.05 * np.array([50.0, 0, 0]))
    assert np.allclose(np.asarray(hp.accel), 0.0)
    assert abs(diag.range_m - 700.0) < 1e-9
    assert diag.candidate_index == 0
    # p_h = p_t − R·弹轴：距离恰为 R
    assert abs(np.linalg.norm(np.array(t.pos) - np.array(hp.pos))
               - diag.range_m) < 1e-6

    # 显式标称距离优先于折扣，且受检测窗顶约束
    cfg_nominal = hc.BasketConfig()
    cfg_nominal.vehicle.drag_k = 0.02
    cfg_nominal.r_capture_max = 500.0
    cfg_nominal.r_capture_nominal = 400.0
    cfg_nominal.capture_discount = 0.1
    hp, diag = hc.Basket(cfg_nominal).compute_with_diag(t, t_h)
    assert hp.feasible, diag.reason
    assert abs(diag.range_m - 400.0) < 1e-9

    # σ̇ 越界 → 阶段 1 调 R：默认 σ̇ ≈ 0.136°/s（5 kg/80° 倾角平台，
    # 阻力前倾贡献小），限到 0.12 需 R ≈ 793，仍在窗内
    cfg_r = hc.BasketConfig()
    cfg_r.vehicle.drag_k = 0.02
    cfg_r.sigma_dot_max_deg_s = 0.12
    hp, diag = hc.Basket(cfg_r).compute_with_diag(t, t_h)
    assert hp.feasible, diag.reason
    assert diag.candidate_index == 1
    assert 770.0 < diag.range_m <= 1000.0

    # σ̇ 限得更死（0.08°/s 需 R > 窗顶 1000）→ 阶段 2 调加速度
    cfg_a = hc.BasketConfig()
    cfg_a.vehicle.drag_k = 0.02
    cfg_a.sigma_dot_max_deg_s = 0.08
    hp, diag = hc.Basket(cfg_a).compute_with_diag(t, t_h)
    assert hp.feasible, diag.reason
    assert diag.candidate_index == 2
    assert np.linalg.norm(np.asarray(hp.accel)) > 0.0
    assert diag.sigma_dot_deg_s <= 0.25 + 1e-6

    # 速度不可行：目标速度超过平台包线，调比也无解
    cfg_s = hc.BasketConfig()
    cfg_s.vehicle.drag_k = 0.02
    cfg_s.vehicle.max_speed = 40.0
    hp, diag = hc.Basket(cfg_s).compute_with_diag(t, t_h)
    assert not hp.feasible
    assert diag.reason == hc.HandoverReject.Speed

    # 倾角饱和判死代码修复：阻力大到所需倾角超过 max_tilt(80°)，
    # vh = 52.5 m/s、drag_k=0.2 时所需倾角 arctan(0.2·52.5²/(5·9.8))
    # ≈ 84.9° > 80°
    cfg_t = hc.BasketConfig()
    cfg_t.vehicle.drag_k = 0.2
    hp, diag = hc.Basket(cfg_t).compute_with_diag(t, t_h)
    assert not hp.feasible
    assert diag.reason == hc.HandoverReject.Tilt, diag.reason

    # 推力截断判据：max_thrust 压到需求推力以下（悬停 49 N + 阻力前倾
    # 合成 ≈ 74 N，压到 60 N 必拒）
    cfg_th = hc.BasketConfig()
    cfg_th.vehicle.drag_k = 0.02
    cfg_th.vehicle.max_thrust = 60.0
    hp, diag = hc.Basket(cfg_th).compute_with_diag(t, t_h)
    assert not hp.feasible
    assert diag.reason == hc.HandoverReject.Thrust, diag.reason

    # 精确离地约束：倾斜弹轴的垂向位移为 R·axis_z，不再按整段 R 下降。
    # 可行距离必须大于旧保守上界 300−50=250，且终点恰好停在最低高度。
    t_low = tgt((5000.0, 0.0, -300.0), (50.0, 0.0, 0.0))
    hp, diag = basket.compute_with_diag(t_low, t_h)
    assert hp.feasible, diag.reason
    r_exact = 250.0 / (-diag.axis[2])
    assert diag.range_m > 250.0
    assert abs(diag.range_m - r_exact) < 1e-9, diag.range_m
    assert abs(hp.pos[2] + cfg.min_altitude_m) < 1e-9

    # 用户场景：目标 100 m、最低交班高度 10 m、名义距离 200 m。
    # 自动压缩到真实弹轴允许的安全距离，不生成地下交班点。
    cfg_low = hc.BasketConfig()
    cfg_low.vehicle.drag_k = 0.02
    cfg_low.min_altitude_m = 10.0
    cfg_low.r_capture_min = 50.0
    cfg_low.r_capture_max = 500.0
    cfg_low.r_capture_nominal = 200.0
    t_100 = tgt((5000.0, 0.0, -100.0), (20.0, 0.0, 0.0))
    hp, diag = hc.Basket(cfg_low).compute_with_diag(t_100, t_h)
    assert hp.feasible, diag.reason
    assert diag.range_m < 200.0
    assert abs(diag.range_m - 90.0 / (-diag.axis[2])) < 1e-9
    assert abs(hp.pos[2] + cfg_low.min_altitude_m) < 1e-9

    # 距离压缩后仍低于捕获下限：明确返回 Geometry，并保留真实弹轴和
    # 压缩后的距离诊断，而不是以默认零轴或后续判据掩盖根因。
    t_ground = tgt((5000.0, 0.0, -30.0), (50.0, 0.0, 0.0))
    hp, diag = basket.compute_with_diag(t_ground, t_h)
    assert not hp.feasible
    assert diag.reason == hc.HandoverReject.Geometry, diag.reason
    assert diag.candidate_index == -1
    assert diag.range_m < cfg.r_capture_min
    assert np.linalg.norm(np.asarray(diag.axis)) > 0.99

    # 无效目标
    bad = hc.TargetState()
    hp, diag = basket.compute_with_diag(bad, t_h)
    assert not hp.feasible and diag.reason == hc.HandoverReject.NoTarget

    # contains（到达判定）：位置容差 + 速度容差 + 距离窗（视轴/捕获几何的
    # 逐拍保持已移至 Guidance 跟随确认段，本函数不再判视轴）
    hp_here = hc.HandoverPoint()
    hp_here.pos = [0.0, 0.0, 0.0]
    hp_here.feasible = True
    # 到达 hp 且目标在距离窗 [50, 1000] 内（R=500）、速度一致（均 0）
    assert basket.contains([0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 1],
                           tgt([0, 0, -500], [0, 0, 0]), hp_here)
    # 速度门限：位置已到、但弹速与交接速度（0）差 40 > 20 → 不到达。
    # 发夹弯去程穿球场景：速度还没转过来，不得触发
    assert not basket.contains([0, 0, 0], [40, 0, 0], [0, 0, 0], [0, 0, 1],
                               tgt([0, 0, -500], [0, 0, 0]), hp_here)
    # 速度在容差内（差 15 < 20）→ 到达
    assert basket.contains([0, 0, 0], [15, 0, 0], [0, 0, 0], [0, 0, 1],
                           tgt([0, 0, -500], [0, 0, 0]), hp_here)
    # 目标距 hp 2000 m，超距离窗顶 → 不到达
    assert not basket.contains([0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 1],
                               tgt([2000, 0, 0], [0, 0, 0]), hp_here)
    # 未到达规划交班点（相距 500 m > 容差）→ 不到达，即便目标在窗内
    hp_far = hc.HandoverPoint()
    hp_far.pos = [500.0, 0.0, 0.0]
    hp_far.feasible = True
    assert not basket.contains([0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 1],
                               tgt([0, 0, -500], [0, 0, 0]), hp_far)
    # 交班点不可行 → 不到达
    hp_bad = hc.HandoverPoint()
    hp_bad.pos = [0.0, 0.0, 0.0]
    assert not basket.contains([0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 1],
                               tgt([0, 0, -500], [0, 0, 0]), hp_bad)

    # needReplan（同基准）：hp 用 t_h=20 s 规划，对应绝对交班时刻 T*
    # 阈值 = max(0.15·|v_t|·t_remain, 150 m)（库默认 replan_shift_ratio /
    # replan_shift_min_m）：|v_t|=50、t_remain=16 → max(120,150)=150 m
    hp0 = basket.compute(t, 20.0)
    assert hp0.feasible and hp0.t_h == 20.0

    # 目标按预测匀速飞 4 s（位置前推 200 m）：
    # 同基准下预测重合，不触发。
    t_flew = tgt((5000.0 + 50.0 * 4.0, 0.0, -3000.0), (50, 0, 0))
    assert not basket.needReplan(hp0, t_flew, 4.0)

    # 目标机动：同样过了 4 s，但额外横偏 1000 m → 预测失配，触发
    t_moved = tgt((5000.0 + 50.0 * 4.0 + 1000.0, 0.0, -3000.0), (50, 0, 0))
    assert basket.needReplan(hp0, t_moved, 4.0)

    # 小机动（横偏 100 m < 阈值 150 m）：不触发
    t_small = tgt((5000.0 + 50.0 * 4.0 + 100.0, 0.0, -3000.0), (50, 0, 0))
    assert not basket.needReplan(hp0, t_small, 4.0)

    # 阈值随剩余时间收紧：再过 10 s（t_remain = 6 s），
    # 阈值 = max(0.15·50·6, 150) = 150（下限生效），横偏 100 m 不触发、
    # 200 m 触发
    t_late = tgt((5000.0 + 50.0 * 14.0 + 100.0, 0.0, -3000.0), (50, 0, 0))
    assert not basket.needReplan(hp0, t_late, 14.0)
    t_late2 = tgt((5000.0 + 50.0 * 14.0 + 200.0, 0.0, -3000.0), (50, 0, 0))
    assert basket.needReplan(hp0, t_late2, 14.0)

    # 已过交班时刻：旧轨迹作废
    assert basket.needReplan(hp0, t_flew, 21.0)

    # t_h 外推生效：t_h = 10 s 时交班点锚在预测位置（前推 500 m）
    hp10 = basket.compute(t, 10.0)
    assert abs(hp10.pos[0] - (hp_def.pos[0] + 50.0 * 10.0)) < 1e-6

    print('PASS 交班点（默认/调R/调加速度/速度不可行/contains/同基准needReplan）')


def test_guidance(hc):
    """Guidance：不可行目标、遇可行即停、双策略一致性、权重生效、进区。"""
    def state(p, v=(0.0, 0.0, 0.0), a=(0.0, 0.0, 0.0)):
        s = hc.PlanState()
        s.pos, s.vel, s.accel = list(p), list(v), list(a)
        return s

    def tgt(pos, vel):
        t = hc.TargetState()
        t.pos, t.vel = list(pos), list(vel)
        t.valid = True
        return t

    # 本机悬停在目标同高度（避免纯爬升段违反 max_climb 限值）
    hover = state((0.0, 0.0, -3000.0))

    # 不可行：目标 50 km 外，t_max(300 s) 内飞不到 → eta=-1、不交班
    g = hc.Guidance(hc.GuidanceConfig())
    far = tgt((50000.0, 0.0, -3000.0), (50.0, 0.0, 0.0))
    out = g.update(hover, far, 0.1)
    assert out.eta_seconds == -1.0 and not out.terminal_confirmed

    # 尾追几何 + 交接速度 1.05×目标速：max_speed 压到 30（< 交接速度
    # 35）→ 速度包线不可行，任何 t_h 都无解
    cfg_tail = hc.GuidanceConfig()
    cfg_tail.vehicle.max_speed = 30.0
    g_tail = hc.Guidance(cfg_tail)
    receding = tgt((2000.0, 0.0, -3000.0), (33.3, 0.0, 0.0))
    r_tail = g_tail.search_first_feasible(hover, receding)
    assert not r_tail.feasible

    # 目标临近截止期：目标迎面 35 m/s、R = 3000 m → 截止期 R/|v_t| ≈ 85.7 s；
    # t_lo = 3000/(54.2+35) ≈ 33.7 s，k·t_lo ≈ 101 s > 85.7 s 被截止期截断。
    # 本机与交接点同高度（−2413 m）保证纯水平段可行；可行解 t_h 必 ≤ 85.7 s
    # （截止期后目标已越过本机，交班点在身后）。
    # 注：悬停在 −3000 m 时长 T 轨迹因爬升/下降率判据不可行，与本窗无关。
    lvl_hp = state((0.0, 0.0, -2413.0))
    head_on = tgt((3000.0, 0.0, -3000.0), (-35.0, 0.0, 0.0))
    r_head = hc.Guidance(hc.GuidanceConfig()).search_first_feasible(lvl_hp, head_on)
    assert r_head.feasible, '迎面目标应存在可行交班轨迹'
    assert r_head.t_h <= 3000.0 / 35.0 + 1e-9, r_head.t_h

    # 只读访问器（仿真动画叠加期望轨迹用）：搜索接口是纯试算，不改内部
    # 状态；update 路径采纳轨迹后 has_traj/replan_count 更新，
    # 无漂移不重规划，大漂移 + 冷却过后 replan_count 递增
    cfg_stitch = hc.GuidanceConfig()
    stitch_s = cfg_stitch.replan_stitch_s
    g_acc = hc.Guidance(cfg_stitch)
    assert not g_acc.has_traj() and g_acc.replan_count() == 0
    r_try = g_acc.search_first_feasible(lvl_hp, head_on)
    assert r_try.feasible and not g_acc.has_traj() \
        and g_acc.replan_count() == 0
    out_acc = g_acc.update(lvl_hp, head_on, 0.1)
    assert g_acc.has_traj() and g_acc.replan_count() == 1
    assert np.all(np.isfinite(out_acc.ref_accel))
    g_acc.update(lvl_hp, head_on, 0.6)      # 无漂移 → 计数不变
    assert g_acc.replan_count() == 1
    old_traj = g_acc.current_traj()
    old_t = 0.6  # 初次规划会重置 traj_t_；第二拍后旧轨迹已执行 0.6 s
    moved = tgt((4000.0, 0.0, -3000.0), (-35.0, 0.0, 0.0))
    out_replan = g_acc.update(lvl_hp, moved, 0.6)  # 漂移 1000 m → 重规划
    assert g_acc.replan_count() == 2
    assert np.all(np.isfinite(out_replan.ref_accel))
    tr = g_acc.current_traj()
    assert tr.feasible() and tr.duration() > stitch_s
    assert abs(out_replan.eta_seconds - tr.duration()) < 1e-9

    # 采纳后的整个冻结窗必须逐点等于旧轨迹未来，不是当前状态到新段起点的
    # 另一条多项式，也不是新旧参考状态的插值。
    for tau in (0.0, 0.5 * stitch_s, stitch_s):
        got = tr.state_at(tau)
        expected = old_traj.state_at(old_t + 0.6 + tau)
        for field in ('pos', 'vel', 'accel'):
            assert np.allclose(np.asarray(getattr(got, field)),
                               np.asarray(getattr(expected, field)), atol=1e-6), \
                (tau, field, getattr(got, field), getattr(expected, field))
    # 拼接点两侧 PVA 连续。
    before = tr.state_at(stitch_s - 1e-7)
    after = tr.state_at(stitch_s + 1e-7)
    for field in ('pos', 'vel', 'accel'):
        assert np.allclose(np.asarray(getattr(before, field)),
                           np.asarray(getattr(after, field)), atol=1e-5)

    # 对已经拼接过的轨迹再次重规划，仍须保留其旧轨迹近端。
    g_acc.update(lvl_hp, moved, 0.6)
    old_stitched = g_acc.current_traj()
    moved_again = tgt((5000.0, 0.0, -3000.0), (-35.0, 0.0, 0.0))
    g_acc.update(lvl_hp, moved_again, 0.6)
    assert g_acc.replan_count() == 3
    restitched = g_acc.current_traj()
    for tau in (0.0, 0.5 * stitch_s, stitch_s):
        got = restitched.state_at(tau)
        expected = old_stitched.state_at(0.6 + 0.6 + tau)
        for field in ('pos', 'vel', 'accel'):
            assert np.allclose(np.asarray(getattr(got, field)),
                               np.asarray(getattr(expected, field)), atol=1e-6)

    # 旧轨迹剩余时间不足冻结窗：保持旧轨迹直到执行完成，不整条重规划。
    cfg_near_end = hc.GuidanceConfig()
    cfg_near_end.replan_stitch_s = 1000.0
    g_near_end = hc.Guidance(cfg_near_end)
    g_near_end.update(lvl_hp, head_on, 0.1)
    g_near_end.update(lvl_hp, head_on, 0.6)
    held = g_near_end.current_traj()
    out_near_end = g_near_end.update(lvl_hp, moved, 0.6)
    assert g_near_end.replan_count() == 1
    held_ref = held.state_at(1.2)
    expected_corr = cfg_near_end.track_gain_k * (
        np.asarray(held_ref.pos) - np.asarray(lvl_hp.pos))
    corr_norm = np.linalg.norm(expected_corr)
    if corr_norm > cfg_near_end.track_max_corr:
        expected_corr *= cfg_near_end.track_max_corr / corr_norm
    expected_vel = np.asarray(held_ref.vel) + expected_corr
    speed = np.linalg.norm(expected_vel)
    max_speed = cfg_near_end.vehicle.max_speed
    if speed > max_speed:
        expected_vel *= max_speed / speed
    assert np.allclose(np.asarray(out_near_end.ref_vel),
                       expected_vel, atol=1e-6)

    # 冻结点之后无可行远端段、但当前状态整条规划有解时，必须回退到整条
    # 重规划，不能为了形式上的“只改远端”而牺牲可达性。
    g_fallback = hc.Guidance(hc.GuidanceConfig())
    g_fallback.update(lvl_hp, head_on, 0.1)
    g_fallback.update(lvl_hp, head_on, 0.6)
    fallback_tgt = tgt((-4000.0, 0.0, -3000.0), (-35.0, 0.0, 0.0))
    expected_full = g_fallback.search_first_feasible(lvl_hp, fallback_tgt)
    assert expected_full.feasible
    g_fallback.update(lvl_hp, fallback_tgt, 0.6)
    assert g_fallback.replan_count() == 2
    fallback = g_fallback.current_traj()
    assert abs(fallback.duration() - expected_full.traj.duration()) < 1e-9
    for field in ('pos', 'vel', 'accel'):
        assert np.allclose(np.asarray(getattr(fallback.state_at(0.0), field)),
                           np.asarray(getattr(expected_full.traj.state_at(0.0), field)),
                           atol=1e-6)

    # 跟随确认段：到达 hp 不立即交班，先以 1.05×目标速度同向跟随，
    # 物理确认条件持续满足且目标不脱离捕获窗才交班。
    # 到达态构造：弹置于 hp，目标也推进到规划交班时刻；规划时域到期后
    # 才允许进入跟随，避免弹道中途穿过交班容差球时提前锁存跟随几何。
    r_arv = hc.Guidance(hc.GuidanceConfig()).search_first_feasible(lvl_hp, head_on)
    th = r_arv.t_h
    v_vec = np.asarray(head_on.vel, dtype=float)
    at_hp = state(r_arv.hp.pos, r_arv.hp.vel)
    arrived = tgt(tuple(np.asarray(head_on.pos, dtype=float) + v_vec * th),
                  tuple(v_vec))
    dt_arrive = th
    confirm_hold = hc.GuidanceConfig().confirm_hold_s
    max_accel = hc.GuidanceConfig().vehicle.max_accel
    g_f = hc.Guidance(hc.GuidanceConfig())
    g_f.update(lvl_hp, head_on, 0.1)             # 首规划
    out = g_f.update(at_hp, arrived, dt_arrive)  # 到达 hp → 进入跟随段
    assert not out.terminal_confirmed, '到达即交班？应为跟随确认段'
    assert out.following
    assert abs(out.eta_seconds - confirm_hold) < 1e-9   # eta = 剩余确认时长
    # 指令加速度限幅：位置误差≈0 时 v_cmd = v_h 恒定，|Δv| 每拍 ≤ max_accel·dt
    prev_v = np.asarray(at_hp.vel, dtype=float)
    outs = []
    for _ in range(int(confirm_hold)):
        out = g_f.update(at_hp, arrived, 1.0)
        dv = np.linalg.norm(np.asarray(out.ref_vel) - prev_v)
        assert dv <= max_accel * 1.0 + 1e-6, dv
        prev_v = np.asarray(out.ref_vel, dtype=float)
        outs.append(out)
    assert not outs[0].terminal_confirmed
    assert outs[-1].terminal_confirmed, \
        '确认判据持续 confirm_hold_s 应形成末端确认'

    # 目标机动脱离捕获窗 → 退出跟随（清轨迹）、重规划、不交班
    g_a = hc.Guidance(hc.GuidanceConfig())
    g_a.update(lvl_hp, head_on, 0.1)
    out = g_a.update(at_hp, arrived, dt_arrive)  # 进入跟随段
    assert not out.terminal_confirmed
    jumped = tgt((4000.0, 0.0, -3000.0), (-35.0, 0.0, 0.0))
    out = g_a.update(at_hp, jumped, 0.6)         # 目标横跳 1 km，R 越窗
    assert not out.terminal_confirmed and not g_a.has_traj()
    out = g_a.update(at_hp, jumped, 0.6)         # 退出跟随后重规划
    assert g_a.replan_count() == 2 and not out.terminal_confirmed

    # t_hi_ratio=1：上界塌缩为 t_lo 本身，窗口内无可达时长 → 无解
    cfg_r1 = hc.GuidanceConfig()
    cfg_r1.t_hi_ratio = 1.0
    r_r1 = hc.Guidance(cfg_r1).search_first_feasible(lvl_hp, head_on)
    assert not r_r1.feasible

    # 可达：静止目标 2 km 外、高度 3000 m；交接点在其下方 R≈700 m 处
    # （高度 ≈2300 m），本机放在交接点同高度 → 纯水平直飞段
    t_near = tgt((2000.0, 0.0, -3000.0), (0.0, 0.0, 0.0))
    lvl = state((0.0, 0.0, -2300.0))
    g2 = hc.Guidance(hc.GuidanceConfig())
    out = g2.update(lvl, t_near, 0.1)
    assert out.eta_seconds > 0.0, out.eta_seconds
    assert out.handover_point.feasible
    assert out.attitude_cmd.thrust > 0.0
    # 连续推进 5 拍：eta 递减（轨迹在飞）
    eta0 = out.eta_seconds
    for _ in range(5):
        out = g2.update(lvl, t_near, 0.1)
    assert out.eta_seconds < eta0

    # 轨迹跟踪位置反馈：实际位置偏离参考轨迹时，速度指令必须包含纠偏量。
    cfg_track = hc.GuidanceConfig()
    g_track = hc.Guidance(cfg_track)
    g_track.update(lvl, t_near, 0.1)
    shifted = state((10.0, 0.0, -2300.0))
    out_track = g_track.update(shifted, t_near, 0.1)
    ref_track = g_track.current_traj().state_at(0.1)
    expected_track = np.asarray(ref_track.vel) + cfg_track.track_gain_k * (
        np.asarray(ref_track.pos) - np.asarray(shifted.pos))
    assert np.allclose(np.asarray(out_track.ref_vel), expected_track, atol=1e-6)

    # 双策略一致性：w_time=1、其余 0 时全评退化为最短可行
    r1 = g2.search_first_feasible(lvl, t_near)
    cfg_c = hc.GuidanceConfig()
    cfg_c.cost.w_time = 1.0
    cfg_c.cost.w_speed = 0.0
    cfg_c.cost.w_accel = 0.0
    r2 = hc.Guidance(cfg_c).search_best_cost(lvl, t_near)
    assert r1.feasible and r2.feasible
    assert abs(r1.t_h - r2.t_h) < 1e-9, (r1.t_h, r2.t_h)

    # 权重生效：w_accel 很大时全评选更长的平缓轨迹（t_h 不小于最短可行）
    cfg_w = hc.GuidanceConfig()
    cfg_w.cost.w_accel = 100.0
    r3 = hc.Guidance(cfg_w).search_best_cost(lvl, t_near)
    assert r3.feasible and r3.t_h >= r1.t_h - 1e-9, (r3.t_h, r1.t_h)

    # 交班：必须到达规划交班点。静止目标 (0,0,-1000) → 交班点 (0,0,-300)
    t_in = tgt((0.0, 0.0, -1000.0), (0.0, 0.0, 0.0))
    g3 = hc.Guidance(hc.GuidanceConfig())
    # 尚未到点（在 hp 同高度后方 200 m，直飞段保证有可行轨迹）→
    # 不进跟随、不交班
    out = g3.update(state((-200.0, 0.0, -300.0)), t_in, 0.1)
    assert not out.terminal_confirmed and not out.following
    # 到达规划交班点 → 进入跟随段（确认判据持续 confirm_hold_s=2 s 才交班）
    at_hp = state((0.0, 0.0, -300.0))
    out = g3.update(at_hp, t_in, 0.1)
    assert out.following and not out.terminal_confirmed
    confirmed = False
    for _ in range(25):                      # 2.5 s / 0.1 s，覆盖 2 s 确认
        out = g3.update(at_hp, t_in, 0.1)
        confirmed = confirmed or out.terminal_confirmed
    assert confirmed, '确认判据持续 confirm_hold_s 应形成末端确认'
    # 锁存：交班是边沿信号，确认过后不再报交班、输出悬停、eta=-1
    out = g3.update(at_hp, t_in, 0.1)
    assert not out.terminal_confirmed and out.eta_seconds == -1.0
    assert abs(out.attitude_cmd.thrust - 5.0 * 9.80665) < 1e-6
    # 末端锁存不依赖后续目标有效性，也不得重新进入其他阶段。
    out = g3.update(at_hp, hc.TargetState(), 0.1)
    assert not out.terminal_confirmed and not out.following
    assert not out.recovering and not g3.has_traj()

    # 目标无效：跟踪段清轨迹悬停；跟随段先退出，目标恢复后再重规划。
    g_invalid = hc.Guidance(hc.GuidanceConfig())
    g_invalid.update(state((-200.0, 0.0, -300.0)), t_in, 0.1)
    assert g_invalid.has_traj()
    out = g_invalid.update(at_hp, hc.TargetState(), 0.1)
    assert not out.following and not g_invalid.has_traj()
    g_invalid.update(state((-200.0, 0.0, -300.0)), t_in, 0.6)
    out = g_invalid.update(at_hp, t_in, 0.1)
    assert out.following
    out = g_invalid.update(at_hp, hc.TargetState(), 0.1)
    assert not out.following and not g_invalid.has_traj()
    out = g_invalid.update(at_hp, t_in, 0.6)
    assert not out.terminal_confirmed and g_invalid.has_traj()

    # 轨迹执行完成但位置残差超过 5 m：目标在捕获窗内时应进入跟随兜底，
    # 不为满足严格 contains 而在末段整条重规划。
    g_end = hc.Guidance(hc.GuidanceConfig())
    g_end.update(state((-200.0, 0.0, -300.0)), t_in, 0.1)
    end_duration = g_end.current_traj().duration()
    near_hp_with_residual = state((10.0, 0.0, -300.0))
    out = g_end.update(near_hp_with_residual, t_in, end_duration)
    assert out.following and not out.terminal_confirmed
    assert g_end.replan_count() == 1

    # 自主决策：确认条件永远无法满足时也不超时退出或重规划。
    cfg_stuck = hc.GuidanceConfig()
    cfg_stuck.confirm_boresight_deg = -1.0     # 构造不可满足的确认条件
    g_stuck = hc.Guidance(cfg_stuck)
    g_stuck.update(state((-200.0, 0.0, -300.0)), t_in, 0.1)
    out = g_stuck.update(at_hp, t_in, 0.1)
    assert out.following and not out.terminal_confirmed
    stuck_replans = g_stuck.replan_count()
    for _ in range(25):                        # 25 s，超过旧默认 20 s 超时
        out = g_stuck.update(at_hp, t_in, 1.0)
        assert out.following and not out.terminal_confirmed
    assert g_stuck.replan_count() == stuck_replans

    # 外部决策：无库内确认倒计时，仅显式接口可结束跟随。
    cfg_ext = hc.GuidanceConfig()
    cfg_ext.enable_internal_terminal_confirmation = False
    cfg_ext.confirm_hold_s = 0.1
    g_ext = hc.Guidance(cfg_ext)
    assert not g_ext.notify_handover_confirmed()       # 未进入跟随不得确认
    g_ext.update(state((-200.0, 0.0, -300.0)), t_in, 0.1)
    out = g_ext.update(at_hp, t_in, 0.1)
    assert out.following and not out.terminal_confirmed and out.eta_seconds == -1.0
    for _ in range(10):                       # 1 s，无内部确认倒计时
        out = g_ext.update(at_hp, t_in, 0.1)
        assert out.following and not out.terminal_confirmed
        assert out.eta_seconds == -1.0
    replan_count = g_ext.replan_count()
    assert g_ext.notify_handover_confirmed()
    assert not g_ext.notify_handover_confirmed()       # 一次性确认
    out = g_ext.update(at_hp, t_in, 0.1)
    assert not out.following and not out.terminal_confirmed
    assert out.eta_seconds == -1.0
    assert g_ext.replan_count() == replan_count  # 确认后不得重规划

    print('PASS Guidance（不可行/可达/双策略/自主与外部交班锁存）')


def test_initial_altitude_recovery(hc):
    """初始低高度由 Guidance 恢复，Planner 只接收恢复后的合法初始状态。"""
    def state(altitude, vz=0.0):
        s = hc.PlanState()
        s.pos = [0.0, 0.0, -altitude]
        s.vel = [0.0, 0.0, vz]
        return s

    tgt = hc.TargetState()
    tgt.valid = True
    tgt.pos = [2000.0, 0.0, -100.0]
    tgt.vel = [-20.0, 0.0, 0.0]
    cfg = hc.GuidanceConfig()
    cfg.planner.min_altitude_m = 10.0
    cfg.vehicle.max_climb = 5.0
    cfg.recovery_gain_k = 1.0
    cfg.recovery_margin_m = 2.0
    cfg.recovery_exit_hold_s = 0.5

    # 合法初始高度不进入恢复。
    normal = hc.Guidance(cfg)
    out = normal.update(state(20.0), tgt, 0.1)
    assert not out.recovering and normal.has_traj()

    # 初始低高度：水平悬停、垂直爬升，全程无 Basket/Planner 轨迹。
    g = hc.Guidance(cfg)
    out = g.update(state(3.0), tgt, 0.1)
    assert out.recovering and not out.following
    assert np.allclose(out.ref_vel[:2], 0.0)
    assert out.ref_vel[2] == -5.0  # min(9, max_climb)，NED 向上为负 z
    assert g.replan_count() == 0 and not g.has_traj()

    # 模拟爬到 12 m；0.5 s 内不能退出，达标后下一拍才从实际状态规划。
    for _ in range(4):
        out = g.update(state(12.0), tgt, 0.1)
        assert out.recovering and g.replan_count() == 0
    out = g.update(state(12.0), tgt, 0.1)
    assert out.recovering and g.replan_count() == 0
    out = g.update(state(12.0), tgt, 0.1)
    assert not out.recovering and g.has_traj()
    assert g.replan_count() == 1
    assert np.allclose(g.current_traj().state_at(0.0).pos, [0.0, 0.0, -12.0])

    # 估计尚未就绪也不阻止恢复；恢复只由首次实际状态触发。
    no_target = hc.TargetState()
    g_no_target = hc.Guidance(cfg)
    out = g_no_target.update(state(3.0), no_target, 0.1)
    assert out.recovering and out.ref_vel[2] < 0.0
    g_late = hc.Guidance(cfg)
    g_late.update(state(20.0), tgt, 0.1)
    out = g_late.update(state(3.0), no_target, 0.1)
    assert not out.recovering

    print('PASS 初始高度恢复（首拍调度/爬升/去抖退出/无效目标）')


def test_target_age_grace(hc):
    """有效估计在龄期宽限内维持跟踪/跟随，超龄后才退出。"""
    def state(pos):
        s = hc.PlanState()
        s.pos = list(pos)
        return s

    tgt = hc.TargetState()
    tgt.valid = True
    tgt.pos = [0.0, 0.0, -1000.0]
    tgt.vel = [0.0, 0.0, 0.0]
    start = state((-200.0, 0.0, -300.0))
    at_hp = state((0.0, 0.0, -300.0))
    cfg = hc.GuidanceConfig()
    cfg.target_invalid_grace_s = 0.5

    # 轨迹跟踪：0.5 s 边界内保留旧轨迹，超龄立即清轨迹并悬停。
    g = hc.Guidance(cfg)
    g.update(start, tgt, 0.1)
    assert g.has_traj()
    tgt.age_s = 0.5
    out = g.update(start, tgt, 0.1)
    assert g.has_traj() and not out.following
    # dt 累加产生的微小越界不能误清轨迹；真实超龄仍须退出。
    tgt.age_s = np.nextafter(0.5, 1.0)
    out = g.update(start, tgt, 0.1)
    assert g.has_traj() and not out.following
    tgt.age_s = 0.5001
    out = g.update(start, tgt, 0.1)
    assert not g.has_traj() and np.allclose(out.ref_vel, 0.0)

    # 跟随：短暂连续丢帧不重置阶段；超过同一龄期阈值才退出。
    tgt.age_s = 0.0
    g_follow = hc.Guidance(cfg)
    g_follow.update(start, tgt, 0.1)
    out = g_follow.update(at_hp, tgt, 0.1)
    assert out.following
    for age_s in (0.1, 0.2, 0.3, 0.4, 0.5):
        tgt.age_s = age_s
        out = g_follow.update(at_hp, tgt, 0.1)
        assert out.following and not out.terminal_confirmed
    tgt.age_s = 0.5001
    out = g_follow.update(at_hp, tgt, 0.1)
    assert not out.following and not g_follow.has_traj()

    # valid=true 也不能携带非法负龄期。
    tgt.age_s = -0.01
    g_invalid_age = hc.Guidance(cfg)
    out = g_invalid_age.update(start, tgt, 0.1)
    assert not g_invalid_age.has_traj() and np.allclose(out.ref_vel, 0.0)

    print('PASS 目标估计龄期宽限（跟踪/跟随/超龄/负龄期）')


def test_planner(hc):
    """轨迹规划：端点自洽、时长不可行、长/短 T 的可行对比、非零末端加速度。"""
    def state(p, v=(0.0, 0.0, 0.0), a=(0.0, 0.0, 0.0)):
        s = hc.PlanState()
        s.pos, s.vel, s.accel = list(p), list(v), list(a)
        return s

    planner = hc.Planner(hc.PlannerConfig())
    s0 = state((0.0, 0.0, 0.0))
    s1 = state((100.0, 0.0, 0.0))

    # 端点自洽：位置/速度/加速度三项都对
    traj = planner.plan(s0, s1, 10.0)
    for t, ref in ((0.0, s0), (10.0, s1)):
        got = traj.state_at(t)
        assert np.allclose(np.asarray(got.pos), ref.pos, atol=1e-6), (t, got.pos)
        assert np.allclose(np.asarray(got.vel), ref.vel, atol=1e-6), (t, got.vel)
        assert np.allclose(np.asarray(got.accel), ref.accel, atol=1e-6), \
            (t, got.accel)

    # 长 T 可行：峰值速度 1.875·h/T = 18.75、峰值加速度 5.77，均在限内
    assert traj.feasible(), traj.violation()
    assert traj.duration() == 10.0

    # 短 T 不可行：峰值速度 93.75 > max_speed、峰值加速度 144 > max_accel；
    # 加速度先越界，故首个原因是 Accel
    traj = planner.plan(s0, s1, 2.0)
    assert not traj.feasible()
    assert traj.violation() == hc.Violation.Accel, traj.violation()

    # 时长不可行：仅 T ≤ 0 不解系数；长时长不再由 Planner 拒绝
    # （搜索上界由 Guidance 追及窗钳位，Planner 是纯数学求解器）
    assert not planner.plan(s0, s1, 0.0).feasible()
    assert planner.plan(s0, s1, 0.0).violation() == hc.Violation.Duration
    assert planner.plan(s0, s1, 400.0).feasible()

    # 非零末端加速度：末端加速度条件严格成立
    s1a = state((100.0, 0.0, 0.0), a=(5.0, 0.0, 0.0))
    traj = planner.plan(s0, s1a, 10.0)
    assert np.allclose(np.asarray(traj.state_at(10.0).accel), [5.0, 0.0, 0.0],
                       atol=1e-6)

    # 分段拼接：总时域包含冻结段；冻结段保留原多项式时间偏置。
    prefix = planner.plan(s0, s1, 10.0)
    join = prefix.state_at(8.0)
    suffix = planner.plan(join, state((180.0, 0.0, 0.0)), 10.0)
    assert suffix.feasible(), suffix.violation()
    stitched = hc.Trajectory.stitch(prefix, 2.0, 6.0, suffix)
    assert stitched.feasible() and abs(stitched.duration() - 16.0) < 1e-9
    for tau in (0.0, 3.0, 6.0):
        got = stitched.state_at(tau)
        expected = prefix.state_at(2.0 + tau)
        for field in ('pos', 'vel', 'accel'):
            assert np.allclose(np.asarray(getattr(got, field)),
                               np.asarray(getattr(expected, field)), atol=1e-6)
    for field in ('pos', 'vel', 'accel'):
        assert np.allclose(np.asarray(getattr(stitched.state_at(6.0), field)),
                           np.asarray(getattr(suffix.state_at(0.0), field)), atol=1e-6)

    # 反复拼接：prefix 自身为多段轨迹时，截取仍不能重置多项式时间。
    suffix2 = planner.plan(suffix.state_at(10.0), state((260.0, 0.0, 0.0)), 10.0)
    assert suffix2.feasible(), suffix2.violation()
    restitched = hc.Trajectory.stitch(stitched, 4.0, 5.0, suffix2)
    assert restitched.feasible() and abs(restitched.duration() - 15.0) < 1e-9
    for tau in (0.0, 2.5, 5.0):
        got = restitched.state_at(tau)
        expected = stitched.state_at(4.0 + tau)
        for field in ('pos', 'vel', 'accel'):
            assert np.allclose(np.asarray(getattr(got, field)),
                               np.asarray(getattr(expected, field)), atol=1e-6)

    print('PASS 轨迹规划（端点/包线/时长/分段及反复拼接连续性）')


def main():
    hc = _load()
    test_imm_matches_midcourse_behavior(hc)
    test_batch_initialize(hc)
    test_stubs_instantiable(hc)
    test_attitude_resolver(hc)
    test_basket(hc)
    test_guidance(hc)
    test_initial_altitude_recovery(hc)
    test_target_age_grace(hc)
    test_planner(hc)
    print('ALL SMOKE TESTS PASSED')


if __name__ == '__main__':
    main()
