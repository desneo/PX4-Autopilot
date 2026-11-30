// 顶层中制导律实现：t_h 搜索（遇可行即停 / 全评取代价最优）+
// Basket → Planner → 轨迹跟踪 → AttitudeResolver → contains 判交班。
#include "midcourse/planner/guidance.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

#include "midcourse/diag_log.h"

namespace midcourse::planner {
namespace dlog = midcourse::diag;
namespace {

constexpr double kDeg2Rad = M_PI / 180.0;
constexpr double kRad2Deg = 180.0 / M_PI;

double norm(const Vec3& a) {
    return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
}

Vec3 add(const Vec3& a, const Vec3& b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

Vec3 sub(const Vec3& a, const Vec3& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

Vec3 scaled(const Vec3& a, double s) {
    return {a[0] * s, a[1] * s, a[2] * s};
}

double dot(const Vec3& a, const Vec3& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

// 由机体 -> NED 四元数取机体 z 轴（旋转矩阵第三列）。
// 机体 z 轴 = 推力方向的反向（FRD：推力沿机体 −z），视轴 = −z。
Vec3 bodyZ(const Quat& q) {
    return {2.0 * (q.x * q.z + q.w * q.y),
            2.0 * (q.y * q.z - q.w * q.x),
            1.0 - 2.0 * (q.x * q.x + q.y * q.y)};
}

std::string vecText(const Vec3& v) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%.1f,%.1f,%.1f", v[0], v[1], v[2]);
    return buf;
}

}  // namespace

Guidance::Guidance(Config cfg)
    : cfg_(cfg),
      basket_(cfg.basket),
      planner_(cfg.planner),
      resolver_(cfg.vehicle),
      corrector_(cfg.corrector) {
    // 外部只配置一份平台包线，内部三个消费者不能各自漂移。
    cfg_.basket.vehicle = cfg_.vehicle;
    cfg_.planner.vehicle = cfg_.vehicle;
    basket_ = Basket(cfg_.basket);
    planner_ = Planner(cfg_.planner);
}

SearchResult Guidance::tryT(const PlanState& s0, const TargetState& tgt,
                            double t_h) const {
    SearchResult r;
    r.t_h = t_h;
    r.hp = basket_.compute(tgt, t_h);
    if (!r.hp.feasible) return r;

    // 交班点作为 planner 的末端状态
    PlanState s1;
    s1.pos = r.hp.pos;
    s1.vel = r.hp.vel;
    s1.accel = r.hp.accel;

    r.traj = planner_.plan(s0, s1, t_h);
    r.feasible = r.traj.feasible();
    return r;
}

// 追及时间窗 [t_lo, t_hi]，纯解析：由弹目距离 R 与目标接近速度
// v_t_close（目标速度沿视线 弹→目标 方向的投影）决定，不含任务定值。
// t 时刻弹需覆盖 D(t) = R + v_t_close·t，必要条件 v_cap·t ≥ D(t) 给出
// 下界 t_lo = R/(v_cap − v_t_close)（v_cap ≤ v_t_close 时为空窗）。
// 上界取两者较小：t_hi_ratio·t_lo（"飞慢一些也能到"的展宽），与
// 目标临近截止期 R/|v_t_close|——目标飞抵弹当前位置后交班点已在身后，
// 仅 v_t_close < 0 时有限。
// 窗口返回前硬钳位到 [1 s, 600 s]：下限防试算 t_h=0 的退化短轨迹，
// 上限防解析上界任意大时扫描失控。
std::pair<double, double> Guidance::catchUpWindow(
    const PlanState& s0, const TargetState& tgt) const {
    const Vec3 los = {tgt.pos[0] - s0.pos[0],
                      tgt.pos[1] - s0.pos[1],
                      tgt.pos[2] - s0.pos[2]};
    const double R = norm(los);
    const double dot = los[0] * tgt.vel[0] + los[1] * tgt.vel[1] +
                       los[2] * tgt.vel[2];
    const double v_t_close = (R > 1e-9) ? dot / R : 0.0;

    // 均值速度上限：五次多项式带末速 v_h 时 v_cap = v_h + (vmax−v_h)/1.875
    // （1.875 为零端速峰值因子；v_h=0 退化 max_speed/1.875，
    //  v_h=vmax 时等于 vmax）
    const double v_h = cfg_.basket.speed_ratio * norm(tgt.vel);
    double v_cap = v_h + (cfg_.vehicle.max_speed - v_h) / 1.875;
    // v_cap 截到"倾角可平衡阻力"的极速 v_drag = √(m·g·tanθmax/drag_k)：
    // max_speed 是运动学限速，在有阻力模型的姿态判据下不可达；不截的话
    // 窗口按 v_cap 说有解，planner 姿态判据却逐个拒——尾追场景白扫全窗。
    // drag_k ≤ 0（无阻力模型）时不截。
    const auto& veh = cfg_.vehicle;
    if (veh.drag_k > 0.0) {
        const double tilt_max = veh.max_tilt_deg * kDeg2Rad;
        const double v_drag =
            std::sqrt(veh.mass * veh.g0 * std::tan(tilt_max) / veh.drag_k);
        v_cap = std::min(v_cap, v_drag);
    }
    if (v_cap - v_t_close <= 0.0) {
        return {std::numeric_limits<double>::infinity(), 0.0};  // 空窗：无解
    }
    const double t_lo = R / (v_cap - v_t_close);
    double t_hi = cfg_.t_hi_ratio * t_lo;
    if (v_t_close < 0.0) {
        t_hi = std::min(t_hi, R / -v_t_close);  // 目标临近截止期
    }
    return {std::max(t_lo, 1.0), std::min(t_hi, 600.0)};
}

SearchResult Guidance::searchFirstFeasible(const PlanState& s0,
                                           const TargetState& tgt) const {
    const auto [t_lo, t_hi] = catchUpWindow(s0, tgt);
    for (double t_h = t_lo; t_h <= t_hi + 1e-9;
         t_h += cfg_.t_scan_step) {
        SearchResult r = tryT(s0, tgt, t_h);
        if (r.feasible) return r;
    }
    return {};
}

SearchResult Guidance::searchBestByCost(const PlanState& s0,
                                        const TargetState& tgt) const {
    const auto [t_lo, t_hi] = catchUpWindow(s0, tgt);
    if (!std::isfinite(t_lo) || t_hi <= t_lo) return {};

    const double W = t_hi - t_lo;
    // 两阶段扫描：粗扫全窗定位代价低谷，再在最优的两个粗格邻域按原步长
    // 细化。代价比 t_h 呈单谷（时间项递增、峰值项随时长递减），粗扫定位
    // 谷点是安全的；取前 2 个粗格各自细化，防约束边界造成的局部多谷漏解。
    // 粗扫步长：全窗约 32 格，且不小于 4 倍细扫步长（太粗会漏谷）。
    const double d_coarse = std::max(4.0 * cfg_.t_scan_step, W / 32.0);

    const auto evalAt = [this, &s0, &tgt](double t_h, SearchResult* best,
                                          double* best_cost) {
        SearchResult r = tryT(s0, tgt, t_h);
        if (!r.feasible) return;
        const double J = cfg_.cost.w_time * t_h +
                         cfg_.cost.w_speed * r.traj.v_peak() +
                         cfg_.cost.w_accel * r.traj.a_peak();
        if (!best->feasible || J < *best_cost) {
            *best = r;
            *best_cost = J;
        }
    };

    // 粗扫：按代价保留最优的两个粗格
    SearchResult coarse0, coarse1;
    double cost0 = 0.0, cost1 = 0.0;
    for (double t_h = t_lo; t_h <= t_hi + 1e-9; t_h += d_coarse) {
        SearchResult r = tryT(s0, tgt, t_h);
        if (!r.feasible) continue;
        const double J = cfg_.cost.w_time * t_h +
                         cfg_.cost.w_speed * r.traj.v_peak() +
                         cfg_.cost.w_accel * r.traj.a_peak();
        if (!coarse0.feasible || J < cost0) {
            coarse1 = coarse0;
            cost1 = cost0;
            coarse0 = r;
            cost0 = J;
        } else if (!coarse1.feasible || J < cost1) {
            coarse1 = r;
            cost1 = J;
        }
    }

    // 细化：两个粗格邻域 [t_c − d_coarse, t_c + d_coarse] 按细扫步长重评，
    // 取全局最优。粗格本身会被重评一次，开销可忽略。
    SearchResult best;
    double best_cost = 0.0;
    const SearchResult* seeds[2] = {&coarse0, &coarse1};
    for (const SearchResult* seed : seeds) {
        if (!seed->feasible) continue;
        const double a = std::max(t_lo, seed->t_h - d_coarse);
        const double b = std::min(t_hi, seed->t_h + d_coarse);
        for (double t_h = a; t_h <= b + 1e-9; t_h += cfg_.t_scan_step) {
            evalAt(t_h, &best, &best_cost);
        }
    }
    return best;
}

Guidance::Output Guidance::update(const PlanState& curState,
                                  const TargetState& tgtState, double dt) {
    Output out;
    // 确认判据实时值仅在跟随段有定义（姿态角速率需要上拍姿态做差分），
    // 其余阶段 NaN。可视化用的视线角在 Python 真值侧计算，不经本通道。
    out.off_boresight_deg = std::numeric_limits<double>::quiet_NaN();
    out.body_rate_deg_s = std::numeric_limits<double>::quiet_NaN();

    // 末端锁存阶段保持原有时序：不再推进轨迹和任务计时。
    if (phase_ != Phase::TerminalConfirmed) {
        traj_t_ += dt;
        t_total_ += dt;

        // 新量测检测：龄期回落 = 估计器喂入新估计（机载/仿真适配层同口径：
        // 新量测重置龄期为小值，中间拍累加）。目标状态真有变化时立即恢复
        // 满速重试，失败退避不掩盖真实的目标变化。
        if (tgtState.age_s < last_tgt_age_s_ - 1e-9) {
            replan_fail_streak_ = 0;
        }
        last_tgt_age_s_ = tgtState.age_s;

        // 首拍仅根据实际初始状态选择是否进入高度恢复；后续越界不复用。
        const double min_altitude = cfg_.planner.min_altitude_m;
        if (!started_) {
            started_ = true;
            if (min_altitude > 0.0 && -curState.pos[2] < min_altitude) {
                enterPhase(Phase::AltitudeRecovery);
            }
        }
        // 恢复不依赖目标。其余活动阶段允许有效估计在宽限龄期内依靠
        // 预测维持；超龄或数值无效才退出。正常跟随没有独立超时。
        // 龄期常由 dt 累加，阈值恰等于量测周期时允许浮点舍入误差；
        // 容差仅消除 0.5 s 边界的数值抖动，不延长业务宽限。
        constexpr double kAgeEps = 1e-9;
        const bool target_usable = tgtState.valid && tgtState.age_s >= 0.0 &&
            tgtState.age_s <= cfg_.target_invalid_grace_s + kAgeEps;
        if (!target_usable && phase_ != Phase::AltitudeRecovery) {
            return updateInvalidTarget(tgtState, out);
        }
    }

    switch (phase_) {
        case Phase::AltitudeRecovery:
            return updateAltitudeRecovery(curState, dt, out);
        case Phase::TrajectoryTracking:
            return updateTrajectoryTracking(curState, tgtState, dt, out);
        case Phase::Following:
            return updateFollowing(curState, tgtState, dt, out);
        case Phase::TerminalConfirmed:
            return updateTerminalConfirmed(out);
    }
    return out;
}

Guidance::Output Guidance::updateAltitudeRecovery(
    const PlanState& curState, double dt, Output out) {
    out.recovering = true;
    out.eta_seconds = -1.0;
    has_traj_ = false;
    const double min_altitude = cfg_.planner.min_altitude_m;
    const double altitude = -curState.pos[2];
    const double recover_altitude = min_altitude + cfg_.recovery_margin_m;
    // NED 下向上为负 z：水平悬停，垂直按高度误差爬升并受平台包线限制。
    const double climb = std::clamp(
        cfg_.recovery_gain_k * (recover_altitude - altitude),
        0.0, cfg_.vehicle.max_climb);
    out.ref_vel = {0.0, 0.0, -climb};
    out.ref_accel = {0.0, 0.0, 0.0};
    out.attitude_cmd = resolver_.resolve(out.ref_vel, out.ref_accel);

    // 高度达到余量且不再下降后去抖；下一拍才从实际状态规划。
    const bool recovered = altitude >= recover_altitude && curState.vel[2] <= 0.0;
    recovery_hold_t_ = recovered ? recovery_hold_t_ + dt : 0.0;
    if (recovery_hold_t_ >= cfg_.recovery_exit_hold_s) {
        enterPhase(Phase::TrajectoryTracking);
        traj_t_ = 0.0;
    }
    return out;
}

Guidance::Output Guidance::updateInvalidTarget(const TargetState& tgt,
                                               Output out) {
    // 限频：本路径逐拍进入；日志只保留 1 Hz 摘要，避免刷屏。
    if (t_total_ - last_invalid_dbg_t_ >= 1.0) {
        last_invalid_dbg_t_ = t_total_;
        const char* why = "INVALID";
        if (tgt.valid) {
            why = tgt.age_s > cfg_.target_invalid_grace_s ? "STALE" : "UNKNOWN";
        }
        dlog::event("guid", "TGT", dlog::Level::Warn,
                    {dlog::f("why", why), dlog::f("valid", tgt.valid),
                     dlog::f("age", tgt.age_s),
                     dlog::f("grace", cfg_.target_invalid_grace_s),
                     dlog::f("t", t_total_)});
    }
    out.attitude_cmd = resolver_.resolve({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
    out.eta_seconds = -1.0;
    enterPhase(Phase::TrajectoryTracking);
    return out;
}

Guidance::Output Guidance::updateTerminalConfirmed(Output out) const {
    out.attitude_cmd = resolver_.resolve({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
    out.eta_seconds = -1.0;
    out.handover_point = hp_;
    return out;
}

// 跟随确认段：刷新交班几何，保持跟随，按物理条件或外部通知确认。
Guidance::Output Guidance::updateFollowing(
    const PlanState& curState, const TargetState& tgtState, double dt,
    Output out) {
    out.following = true;
    // t_h=0：只刷新跟随几何，不生成新轨迹、不重置 traj_t_。
    // 瞬时估计无解时保留上一拍几何，避免锚点跳成无效值。
    const HandoverPoint follow_hp = basket_.compute(tgtState, 0.0);
    Vec3 anchor;
    if (follow_hp.feasible) {
        // 可行时锚点即交班点本身；(axis, R) 同步刷新供不可行时回退。
        anchor = follow_hp.pos;
        const Vec3 d = sub(tgtState.pos, follow_hp.pos);
        R_follow_ = norm(d);
        axis_follow_ = R_follow_ > 1e-9 ? scaled(d, 1.0 / R_follow_)
                                        : Vec3{0.0, 0.0, 0.0};
    } else {
        // 不可行回退：保持上一拍相对几何，锚点随目标估计平移。
        anchor = sub(tgtState.pos, scaled(axis_follow_, R_follow_));
    }
    applyFollowCommand(curState, tgtState, dt, out);
    out.handover_point = hp_;
    out.handover_point.pos = anchor;  // 输出活锚点，hp_ 仍是重规划基准

    // 弹目距离越出捕获窗：退出跟随，下一拍重规划，不形成末端确认。
    const Vec3 los = sub(tgtState.pos, curState.pos);
    const double R = norm(los);
    const double tol = cfg_.basket.tol_pos_m;
    if (R < cfg_.basket.r_capture_min - tol ||
        R > cfg_.basket.r_capture_max + tol) {
        enterPhase(Phase::TrajectoryTracking);
        out.eta_seconds = -1.0;
        return out;
    }

    // 自主确认：目标离视轴与弹轴角速率同时达标并持续指定时长。
    const Vec3 z_now = bodyZ(out.attitude_cmd.q);
    const Vec3 los_n = R > 1e-9 ? scaled(los, 1.0 / R) : Vec3{0, 0, 0};
    const double off_boresight =
        std::acos(std::clamp(dot(los_n, scaled(z_now, -1.0)), -1.0, 1.0));
    double body_rate = 0.0;
    if (have_axis_prev_ && dt > 1e-9) {
        body_rate = std::acos(std::clamp(dot(z_now, axis_prev_), -1.0, 1.0)) /
                    dt;
    }
    axis_prev_ = z_now;
    have_axis_prev_ = true;
    out.off_boresight_deg = off_boresight * kRad2Deg;
    out.body_rate_deg_s = body_rate * kRad2Deg;
    const bool steady =
        off_boresight <= cfg_.confirm_boresight_deg * kDeg2Rad &&
        body_rate <= cfg_.confirm_rate_deg_s * kDeg2Rad;
    if (cfg_.enable_internal_terminal_confirmation) {
        hold_t_ = steady ? hold_t_ + dt : 0.0;
        out.eta_seconds = cfg_.confirm_hold_s - hold_t_;
        if (hold_t_ >= cfg_.confirm_hold_s) {
            enterPhase(Phase::TerminalConfirmed);
            out.terminal_confirmed = true;
            out.eta_seconds = 0.0;
            dlog::event("guid", "TERM", dlog::Level::Info,
                        {dlog::f("latch", true),
                         dlog::f("why", "AUTO"),
                         dlog::f("ob", out.off_boresight_deg),
                         dlog::f("rate", out.body_rate_deg_s),
                         dlog::f("hold", hold_t_), dlog::f("t", t_total_)});
        }
    } else {
        // 外部模式只由 notifyHandoverConfirmed() 结束跟随。
        hold_t_ = 0.0;
        out.eta_seconds = -1.0;
    }
    return out;
}

Guidance::Output Guidance::updateTrajectoryTracking(
    const PlanState& curState, const TargetState& tgtState, double dt,
    Output out) {
    // 无轨迹或交班点漂移超限 → 重新规划（仅轨迹跟踪段调用）
    replanIfNeeded(curState, tgtState);

    // 规划失败：悬停等待
    if (!has_traj_) {
        out.attitude_cmd = resolver_.resolve({0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
        out.eta_seconds = -1.0;
        return out;
    }

    // 参考状态：超时按端点保持（多项式外推按 t^5 发散，不外推）。
    // 重规划后的近端直接沿用旧轨迹，参考状态不做新旧插值。
    const double t_eval = std::min(traj_t_, traj_.duration());
    const PlanState ref = traj_.state_at(t_eval);

    // 闭环轨迹跟踪：参考速度前馈 + 实际位置相对参考轨迹的受限反馈。
    // 仅跟踪 ref.vel 时，平台响应滞后及多次旧段拼接会积累位置误差，
    // 无法可靠满足交班点的位置容差。修正量与总速度均受平台包线约束。
    Vec3 pos_corr = scaled(sub(ref.pos, curState.pos), cfg_.track_gain_k);
    const double corr_norm = norm(pos_corr);
    if (corr_norm > cfg_.track_max_corr && corr_norm > 1e-9) {
        pos_corr = scaled(pos_corr, cfg_.track_max_corr / corr_norm);
    }
    Vec3 track_vel = add(ref.vel, pos_corr);
    const double track_speed = norm(track_vel);
    const double max_speed = cfg_.vehicle.max_speed;
    if (track_speed > max_speed && track_speed > 1e-9) {
        track_vel = scaled(track_vel, max_speed / track_speed);
    }
    out.attitude_cmd = resolver_.resolve(track_vel, ref.accel);
    out.eta_seconds = hp_.t_h - traj_t_;
    out.handover_point = hp_;
    out.ref_accel = ref.accel;

    // 到达判定：严格 PVA 容差满足时可提前进入跟随；轨迹正常执行完成后，
    // 只要目标已在捕获窗内，也允许带局部残差进入跟随，由跟随位置环收敛，
    // 避免为了严格满足 5 m 容差而在末段反复整条重规划。
    const Vec3 los = sub(tgtState.pos, curState.pos);
    const double range = norm(los);
    const double tol = cfg_.basket.tol_pos_m;
    const bool in_capture_window =
        range >= cfg_.basket.r_capture_min - tol &&
        range <= cfg_.basket.r_capture_max + tol;
    const bool trajectory_finished = traj_t_ >= traj_.duration();
    const bool strict_arrival = basket_.contains(
        curState.pos, curState.vel, curState.accel,
        {0.0, 0.0, 1.0}, tgtState, hp_);
    if (strict_arrival || (trajectory_finished && in_capture_window)) {
        // 到达规划交班点：进入跟随段等待真正末端确认，不表示已经交班。
        enterFollowing(curState, tgtState);
        // 保持原时序：到达当拍立即输出跟随指令。
        out.following = true;
        applyFollowCommand(curState, tgtState, dt, out);
        out.eta_seconds = cfg_.enable_internal_terminal_confirmation
            ? cfg_.confirm_hold_s : -1.0;
    } else {
        out.ref_vel = track_vel;  // 前馈 + 位置反馈（速度档平台直接跟踪）
    }
    return out;
}

const char* Guidance::phaseName(Phase phase) {
    switch (phase) {
        case Phase::AltitudeRecovery:
            return "RECOVERY";
        case Phase::TrajectoryTracking:
            return "TRACK";
        case Phase::Following:
            return "FOLLOW";
        case Phase::TerminalConfirmed:
            return "TERMINAL";
    }
    return "UNKNOWN";
}

Guidance::Diagnostics Guidance::diagnostics() const {
    Diagnostics d;
    d.phase = phaseName(phase_);
    d.has_traj = has_traj_;
    d.terminal_latched = phase_ == Phase::TerminalConfirmed;
    d.replan_count = replan_count_;
    d.plan_attempts = plan_attempts_;
    d.replan_fail_streak = replan_fail_streak_;
    d.hold_s = hold_t_;
    d.recovery_hold_s = recovery_hold_t_;
    d.plan_sigma = plan_sigma_;
    d.last_replan_reason = last_replan_reason_;
    return d;
}

void Guidance::enterPhase(Phase next) {
    const Phase prev = phase_;
    phase_ = next;
    switch (next) {
        case Phase::AltitudeRecovery:
            has_traj_ = false;
            recovery_hold_t_ = 0.0;
            break;
        case Phase::TrajectoryTracking:
            has_traj_ = false;
            recovery_hold_t_ = 0.0;
            break;
        case Phase::Following:
            // 轨迹保留至跟随结束；阶段专用状态由 enterFollowing 初始化。
            break;
        case Phase::TerminalConfirmed:
            has_traj_ = false;
            hold_t_ = 0.0;
            break;
    }
    // 同阶段重入（如无效目标逐拍重置轨迹）不重复打事件。
    if (prev != next) {
        dlog::event("guid", "PHASE", dlog::Level::Info,
                    {dlog::f("from", phaseName(prev)),
                     dlog::f("to", phaseName(next)), dlog::f("t", t_total_),
                     dlog::f("has_traj", has_traj_),
                     dlog::f("replan", replan_count_),
                     dlog::f("fail", replan_fail_streak_)});
    }
}

void Guidance::enterFollowing(const PlanState& curState,
                              const TargetState& tgtState) {
    enterPhase(Phase::Following);
    hold_t_ = 0.0;
    err_filt_ = Vec3{0.0, 0.0, 0.0};
    vel_filt_ = tgtState.vel;
    have_axis_prev_ = false;
    // 保持 Basket 设计的弹目几何，不冻结进入瞬间的实际几何。
    const Vec3 d = sub(tgtState.pos, hp_.pos);
    R_follow_ = norm(d);
    axis_follow_ = R_follow_ > 1e-9 ? scaled(d, 1.0 / R_follow_)
                                    : Vec3{0.0, 0.0, 0.0};
    // 速度指令速率限幅以弹实际速度播种，保证进入瞬间指令连续。
    v_cmd_prev_ = curState.vel;
}

void Guidance::applyFollowCommand(const PlanState& curState,
                                  const TargetState& tgtState, double dt,
                                  Output& out) {
    const Vec3 v_cmd = followVelocity(curState.pos, tgtState.pos,
                                      tgtState.vel, dt, &out.ref_accel);
    // 保持原控制律：速度指令闭环，姿态反解不叠加该加速度诊断通道。
    out.attitude_cmd = resolver_.resolve(v_cmd, {0.0, 0.0, 0.0});
    out.ref_vel = v_cmd;
}

bool Guidance::notifyHandoverConfirmed() {
    if (cfg_.enable_internal_terminal_confirmation ||
        phase_ != Phase::Following) {
        return false;
    }
    enterPhase(Phase::TerminalConfirmed);
    return true;
}

Vec3 Guidance::followVelocity(const Vec3& m_pos, const Vec3& tgt_pos,
                              const Vec3& tgt_vel, double dt,
                              Vec3* a_cmd) {
    // 目标速度低通：估计噪声不直接进指令，进入跟随时以当时估计播种。
    const double a_v = std::min(1.0, dt / std::max(cfg_.follow_vel_tau_s, 1e-9));
    vel_filt_ = add(vel_filt_, scaled(sub(tgt_vel, vel_filt_), a_v));
    const Vec3 v_h = scaled(vel_filt_, cfg_.basket.speed_ratio);
    const Vec3 anchor = sub(tgt_pos, scaled(axis_follow_, R_follow_));
    // 锚点误差一阶低通：削弱 IMM 量测跳变被增益放大后的指令噪声。
    const Vec3 err_raw = sub(anchor, m_pos);
    err_filt_ = add(err_filt_, scaled(sub(err_raw, err_filt_),
                                      cfg_.follow_filter_a));
    Vec3 v_cmd = add(v_h, scaled(err_filt_, cfg_.follow_gain_k));
    const double v_norm = norm(v_cmd);
    if (v_norm > cfg_.vehicle.max_speed && v_norm > 1e-9) {
        v_cmd = scaled(v_cmd, cfg_.vehicle.max_speed / v_norm);
    }
    // 指令速率限幅：|v_cmd − 上一拍指令| ≤ max_accel·dt，防指令跳变
    // 震荡。基准必须是上一拍"指令"而非弹的实际速度——速度档平台的
    // 加速度限幅由平台自己做（a_max + 一阶滞后）；若钉在实速上，
    // 指令永远只能偏离实速 max_accel·dt（如 0.2 m/s），平台速度环
    // 只剩 k_v·0.2 ≈ 0.8 m/s² 的拉力，被二次阻力在 ~8 m/s 处平衡，
    // 跟随段弹速塌陷、永远追不上目标（single_20261025_160340 实测）
    const Vec3 dv = sub(v_cmd, v_cmd_prev_);
    const double dv_norm = norm(dv);
    const double dv_max = cfg_.vehicle.max_accel * dt;
    if (dv_norm > dv_max && dv_norm > 1e-9) {
        v_cmd = add(v_cmd_prev_, scaled(dv, dv_max / dv_norm));
    }
    if (a_cmd) {
        *a_cmd = dt > 1e-9 ? scaled(sub(v_cmd, v_cmd_prev_), 1.0 / dt)
                           : Vec3{0.0, 0.0, 0.0};
    }
    v_cmd_prev_ = v_cmd;
    return v_cmd;
}

// 重规划：近端冻结旧轨迹，仅替换冻结点之后的远端段。
bool Guidance::replanIfNeeded(const PlanState& s0, const TargetState& tgt) {
    // 本拍已到达旧交班点时，让 update 后半段进入 Following；即使轨迹刚好
    // 到期也不能先用重规划换掉 hp，否则真实到达会被误判成需要继续追踪。
    if (has_traj_ && basket_.contains(s0.pos, s0.vel, s0.accel,
                                      {0.0, 0.0, 1.0}, tgt, hp_)) {
        last_replan_reason_ = "ARRIVED";
        return false;
    }
    // 预测不确定度与 Basket::needReplan 噪声门同一函数口径（basket.h）
    bool need = !has_traj_;
    const char* reason = has_traj_ ? "NONE" : "NO_TRAJ";
    if (has_traj_) {
        if (basket_.needReplan(hp_, tgt, traj_t_)) {
            need = true;
            reason = "DRIFT";
        } else if (plan_sigma_ > 0.0) {
            // 估计改善触发：当前不确定度显著低于采纳轨迹时的值 →
            // 旧轨迹是用差估计做的（交班点可能偏了几百米），趁估计
            // 收敛重算；与漂移触发互补：漂移管"目标变了"，本条管"估计变准了"
            const double t_remain = std::max(hp_.t_h - traj_t_, 0.0);
            if (predSigma(tgt, t_remain) <
                cfg_.replan_improve_ratio * plan_sigma_) {
                need = true;
                reason = "SIGMA_IMPROVE";
            }
        }
    }
    if (!need) {
        last_replan_reason_ = "NONE";  // 旧轨迹仍有效
        return false;
    }

    // ============= need为真 重规划 =============
    // 冷却：距上次尝试不足当前间隔时继续飞旧轨迹（若有）。间隔随连续
    // 失败次数指数退避（min×2^n，封顶 max）；失败重试时目标估计基本未变，
    // 扫描结论不会变，拉长间隔是纯算力收益；成功或新量测到达时恢复。
    const double interval = std::min(
        cfg_.replan_max_interval,
        cfg_.replan_min_interval * std::pow(2.0, replan_fail_streak_));
    if (t_total_ - last_replan_t_ < interval) {
        last_replan_reason_ = "COOLDOWN";
        return false;
    }
    // 无论成败都记时：失败和临近交班的保持也占一次尝试，避免逐拍全窗扫描。
    last_replan_t_ = t_total_;
    ++plan_attempts_;
    last_replan_reason_ = reason;
    const double range = norm(sub(tgt.pos, s0.pos));

    const auto search = [this](const PlanState& start, const TargetState& target) {
        return cfg_.use_cost_search ? searchBestByCost(start, target)
                                    : searchFirstFeasible(start, target);
    };
    const bool had_old_traj = has_traj_;
    const double old_t = traj_t_;
    const double stitch_s = cfg_.replan_stitch_s;
    const double old_remaining = had_old_traj ? hp_.t_h - old_t : 0.0;

    // 末段不再整条重规划：继续旧轨迹直到终点，避免异步规划起点与执行起点
    // 不一致造成指令突变。到终点后若仍在捕获窗内，由 update 进入跟随兜底；
    // 只有已经越过终点且目标在捕获窗外，才允许从当前状态重新中段规划。
    if (had_old_traj && stitch_s > 0.0 && old_remaining <= stitch_s) {
        const double range = norm(sub(tgt.pos, s0.pos));
        const double tol = cfg_.basket.tol_pos_m;
        const bool in_capture_window =
            range >= cfg_.basket.r_capture_min - tol &&
            range <= cfg_.basket.r_capture_max + tol;
        if (old_remaining > 0.0 || in_capture_window) {
            last_replan_reason_ = "STITCH_HOLD";
            return false;
        }
    }

    SearchResult r;
    bool used_stitch = false;
    // 只有旧轨迹剩余时域足以覆盖完整冻结窗时才拼接。
    if (had_old_traj && stitch_s > 0.0 && old_remaining > stitch_s) {
        // 新段起点必须取旧轨迹未来状态，而非弹当前状态；这样采纳后的前
        // stitch_s 秒与旧轨迹逐点一致，拼接点位置/速度/加速度也天然连续。
        const PlanState s_join = traj_.state_at(old_t + stitch_s);
        TargetState tgt_join = tgt;
        tgt_join.pos = add(tgt.pos, add(scaled(tgt.vel, stitch_s),
                                       scaled(tgt.accel, 0.5 * stitch_s * stitch_s)));
        tgt_join.vel = add(tgt.vel, scaled(tgt.accel, stitch_s));
        r = search(s_join, tgt_join);
        if (r.feasible) {
            Trajectory stitched = Trajectory::stitch(traj_, old_t, stitch_s, r.traj);
            if (stitched.feasible()) {
                r.traj = stitched;
                used_stitch = true;
                // hp/ETA/重规划判据都使用本次采纳起的总交班时域。
                r.hp.t_h += stitch_s;
                r.t_h += stitch_s;
            } else {
                r = SearchResult{};
            }
        }
        // 固定近端后远端可能无解；此时允许整条重规划，优先保证可达性。
        if (!r.feasible) r = search(s0, tgt);
    } else {
        r = search(s0, tgt);
    }

    if (r.feasible) {
        traj_ = r.traj;
        hp_ = r.hp;
        traj_t_ = 0.0;
        has_traj_ = true;
        plan_sigma_ = predSigma(tgt, r.hp.t_h);  // 记录采纳时刻的估计质量
        replan_fail_streak_ = 0;  // 成功：恢复满速重规划
        ++replan_count_;  // 规划内容变化，可视化侧据此刷新期望轨迹快照
        dlog::event("guid", "PLAN", dlog::Level::Info,
                    {dlog::f("ok", true), dlog::f("try", plan_attempts_),
                     dlog::f("why", reason), dlog::f("t_h", r.t_h),
                     dlog::f("hp", vecText(r.hp.pos)),
                     dlog::f("range", range),
                     dlog::f("replan", had_old_traj),
                     dlog::f("stitch", used_stitch),
                     dlog::f("sig", plan_sigma_), dlog::f("t", t_total_)});
        return true;
    }
    // 搜索失败：保留旧轨迹（若有）继续飞；无轨迹则维持悬停。
    // 记一次失败，冷却间隔按 2^n 退避，抑制悬停期的全窗扫描风暴。
    ++replan_fail_streak_;
    dlog::event("guid", "PLAN", dlog::Level::Warn,
                {dlog::f("ok", false), dlog::f("try", plan_attempts_),
                 dlog::f("why", reason),
                 dlog::f("streak", replan_fail_streak_),
                 dlog::f("range", range), dlog::f("s0", vecText(s0.pos)),
                 dlog::f("tgt", vecText(tgt.pos)), dlog::f("t", t_total_)});
    return false;
}

}  // namespace midcourse::planner
