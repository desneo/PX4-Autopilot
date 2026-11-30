# -*- coding: utf-8 -*-
"""跟随段发散问题离线复现（调试用，不入库）。

理想跟踪假设：弹速严格等于指令速度（无平台动力学滞后），
目标匀速直线。复现仿真中"跟随进入后弹速塌陷"是否由 Guidance
跟随律本身引起。
"""
import importlib.util
import glob
import numpy as np

p = glob.glob('/mnt/d/myProject/lanjiedan/midcourse_alg/build/midcourse_alg_cpp*.so')[0]
s = importlib.util.spec_from_file_location('midcourse_alg_cpp', p)
hc = importlib.util.module_from_spec(s)
s.loader.exec_module(hc)

cfg = hc.GuidanceConfig()
b = cfg.basket
b.tol_pos_m = 150.0
b.replan_shift_ratio = 0.15
b.replan_shift_min_m = 150.0
b.capture_discount = 0.4
b.min_altitude_m = 10.0
cfg.planner.min_altitude_m = 10.0
cfg.t_scan_step = 1.0
cfg.use_cost_search = True
cfg.cost.w_time = 1.0
cfg.cost.w_speed = 0.5
cfg.follow_gain_k = 0.15
cfg.follow_filter_a = 0.3
cfg.enable_internal_terminal_confirmation = False
cfg.replan_improve_ratio = 0.5
# 与仿真一致：适配层只覆盖 max_speed/max_climb/max_descent/max_accel
cfg.vehicle.max_speed = 69.4
cfg.vehicle.max_climb = 5.0
cfg.vehicle.max_descent = 5.0
cfg.vehicle.max_accel = 10.0
cfg.basket = b

g = hc.Guidance(cfg)

dt = 0.02
# NED：弹原点悬停起步，目标 x=4000 高 1010 m，以 -20 m/s 迎面飞来
mp = np.array([0.0, 0.0, -1000.0])
mv = np.array([0.0, 0.0, 0.0])
tp0 = np.array([4000.0, 0.0, -1010.0])
tv = np.array([-20.0, 0.0, 0.0])

st = hc.PlanState()
tg = hc.TargetState()
tg.valid = True
tg.vel = list(tv)

prev_v = mv.copy()
follow_enter_t = None
for k in range(int(300 / dt)):
    t = k * dt
    tp = tp0 + tv * t
    tg.pos = list(tp)
    st.pos = list(mp)
    st.vel = list(mv)
    st.accel = list((mv - prev_v) / dt)
    prev_v = mv.copy()

    out = g.update(st, tg, dt)
    v_cmd = np.asarray(out.ref_vel, dtype=float)

    if out.following and follow_enter_t is None:
        follow_enter_t = t
        print('=== ENTER FOLLOW at t=%.1f ===' % t)
    if k % int(1.0 / dt) == 0 or (out.following and k % int(0.2 / dt) == 0):
        R = np.linalg.norm(tp - mp)
        hp = np.asarray(out.handover_point.pos, dtype=float)
        d_hp = np.linalg.norm(mp - hp) if out.handover_point.feasible else float('nan')
        print('t=%6.1f traj=%d fol=%d repl=%2d R=%7.1f d_hp=%7.1f eta=%7.2f '
              'mp=(%8.1f,%6.1f,%7.1f) v_cmd=(%6.2f,%6.2f,%6.2f) mv=(%6.2f,%6.2f,%6.2f)' %
              (t, g.has_traj(), out.following, g.replan_count(), R, d_hp,
               out.eta_seconds, mp[0], mp[1], mp[2],
               v_cmd[0], v_cmd[1], v_cmd[2], mv[0], mv[1], mv[2]))
    # 理想跟踪
    mv = v_cmd
    mp = mp + mv * dt

print('done. follow_enter_t =', follow_enter_t)
