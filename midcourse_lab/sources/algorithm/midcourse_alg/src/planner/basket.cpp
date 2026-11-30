// 交班区实现。
//
// compute 的主体是三个交接量的计算，调节链只是对它们的修正：
//   1. 交接速度 vh = speed_ratio × v_t（同向放大）
//   2. 交接加速度 ah = 0（默认）
//   3. 交接姿态：solveThrust(vh, ah) 反解推力，弹轴 = 推力方向
//   4. 交接距离 R = 折扣 × 窗顶（默认）
// 判据不满足时按"距离 → 加速度 → 速度比"的顺序修正上面三个量。
// contains / needReplan：纯几何判断。
#include "midcourse/planner/basket.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace midcourse::planner {
namespace {

constexpr double kEps = 1e-9;
constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
constexpr double kSpeedStep = 0.05;  // 速度比扫描步长

// ---- 向量小工具 ----
Vec3 sub(const Vec3& a, const Vec3& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
Vec3 add(const Vec3& a, const Vec3& b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
Vec3 scaled(const Vec3& a, double k) {
    return {a[0] * k, a[1] * k, a[2] * k};
}
double dot(const Vec3& a, const Vec3& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]};
}
double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
Vec3 normalized(const Vec3& a) {
    const double n = norm(a);
    return n < kEps ? Vec3{0.0, 0.0, 0.0} : scaled(a, 1.0 / n);
}
double angleBetween(const Vec3& a, const Vec3& b) {
    const double c = std::clamp(dot(a, b) / std::max(norm(a) * norm(b), kEps),
                                -1.0, 1.0);
    return std::acos(c);
}

// 交接时刻视线角速率 σ̇ = |v_rel × axis| / R（v_rel = v_h − v_t）。
double sigmaDot(const Vec3& vh, const Vec3& vt, const Vec3& axis, double R) {
    return norm(cross(sub(vh, vt), axis)) / R;
}

}  // namespace

Basket::Basket(BasketConfig cfg) : cfg_(cfg), resolver_(cfg_.vehicle) {}

HandoverPoint Basket::compute(const TargetState& tgt, double t_h) const {
    return compute(tgt, t_h, nullptr);
}

HandoverPoint Basket::compute(const TargetState& tgt, double t_h,
                              HandoverDiagnostics* diag) const {
    HandoverPoint hp;
    // 诊断输出清零，避免残留上一次调用的结果
    if (diag) *diag = HandoverDiagnostics{};
    // 目标估计不可用：直接返回不可行，不做任何计算
    if (!tgt.valid) {
        hp.feasible = false;
        if (diag) diag->reason = HandoverReject::NoTarget;
        return hp;
    }

    const double sigma_max_rad = cfg_.sigma_dot_max_deg_s * kDeg2Rad;
    // 目标状态按匀加速（CA）外推到交班时刻：目标机动时 IMM 的机动模型
    // 概率升高、融合加速度非零，此时匀速直线外推本身就错——v_pred/p_pred
    // 都走加速度通道传播（加速度为零时退化为原匀速外推）。
    // 后续所有几何量都基于预测态，而不是当前值
    const Vec3 v_pred = add(tgt.vel, scaled(tgt.accel, t_h));
    const Vec3 p_pred = add(tgt.pos, add(scaled(tgt.vel, t_h),
                                         scaled(tgt.accel, 0.5 * t_h * t_h)));

    // ---- 三个交接量的默认计算 ----
    // 1. 交接速度：目标预测速度同向放大 speed_ratio 倍
    double k = cfg_.speed_ratio;
    Vec3 vh = scaled(v_pred, k);
    // 2. 交接加速度：默认零
    Vec3 ah{0.0, 0.0, 0.0};
    // 4. 交接距离：优先使用任务给定的标称值；未给定时兼容旧的
    // “折扣 × 检测窗顶”口径。按真实弹轴垂向分量压缩到精确离地上界。
    const double R_nominal = cfg_.r_capture_nominal > 0.0
        ? cfg_.r_capture_nominal
        : cfg_.capture_discount * cfg_.r_capture_max;
    const Vec3 axis0 = resolver_.solveThrust(vh, ah).axis;
    double R = std::min({R_nominal, cfg_.r_capture_max,
                         maxRangeByAlt(p_pred, axis0)});
    // 距离压缩到检测窗下限仍不满足离地约束：保留实际上界和真实弹轴诊断。
    if (R < cfg_.r_capture_min) {
        R = std::max(R, 0.0);
        if (diag) {
            CandidateResult rejected;
            rejected.why = HandoverReject::Geometry;
            rejected.sol = resolver_.solveThrust(vh, ah);
            fillDiag(vh, ah, R, v_pred, rejected, /*step=*/-1, diag);
        }
        return hp;
    }

    // ---- 判据与调节链：σ̇ 越界时依次修正 R → a_h → k ----
    CandidateResult result = judge(sigma_max_rad, vh, ah, R, p_pred, v_pred);
    int step = 0;

    // 修正1：调大交接距离 R（σ̇ ∝ 1/R）
    if (!result.ok && result.why == HandoverReject::LosRate) {
        R = adjustRange(sigma_max_rad, vh, R, result.sol.axis, p_pred, v_pred);
        result = judge(sigma_max_rad, vh, ah, R, p_pred, v_pred);
        if (result.ok) step = 1;
    }

    // 修正2：反解一个非零的交接加速度，把弹轴掰到 σ̇ 边界
    if (!result.ok && result.why == HandoverReject::LosRate) {
        ah = adjustAccel(sigma_max_rad, vh, R, result.sol.axis, v_pred);
        const Vec3 axis_a = resolver_.solveThrust(vh, ah).axis;
        R = std::min(R, maxRangeByAlt(p_pred, axis_a));
        result = judge(sigma_max_rad, vh, ah, R, p_pred, v_pred);
        if (result.ok) step = 2;
    }

    // 修正3：调速度比 k（v_h = k × v_t），每个 k 先试 a_h = 0 再试修正2 的 a_h。
    // 加速度越界时本阶段无意义（a_h 已到包线，调 k 救不回），跳过。
    if (!result.ok && result.why != HandoverReject::Accel) {
        const Vec3 zero{0.0, 0.0, 0.0};
        for (const double k_try : speedRatioScan(v_pred, k)) {
            for (const Vec3& a_try : {zero, ah}) {
                const Vec3 vh_try = scaled(v_pred, k_try);
                const Vec3 axis_try = resolver_.solveThrust(vh_try, a_try).axis;
                const double r_try = std::min(R, maxRangeByAlt(p_pred, axis_try));
                CandidateResult r =
                    judge(sigma_max_rad, vh_try, a_try, r_try, p_pred, v_pred);
                if (r.ok) {
                    k = k_try;
                    vh = vh_try;
                    ah = a_try;
                    R = r_try;
                    result = r;
                    step = 3;
                    break;
                }
                result = r;  // 记住最后失败原因，作为整体结果
            }
            if (result.ok) break;
        }
    }

    // 全部判据通过：组装交班点输出
    if (result.ok) {
        hp.feasible = true;
        hp.vel = vh;
        hp.accel = ah;
        hp.t_h = t_h;
        // 交接时目标沿弹轴距离 R：p_h = p_pred − R·弹轴 基于预测位置计算
        hp.pos = sub(p_pred, scaled(result.sol.axis, R));
    }
    // 有诊断出参时填入最终结果（可行与否都填）
    if (diag) {
        fillDiag(vh, ah, R, v_pred, result, step, diag);
    }
    return hp;
}

// 精确离地约束：NED 下 p_h = p_t − R·axis，故交班高度
// h_h = −pt_z + R·axis_z。弹轴向上时 axis_z<0，距离过大会降低交班高度；
// 弹轴水平或向下时交班点不随 R 降低，无需用该约束压缩距离。
double Basket::maxRangeByAlt(const Vec3& pt, const Vec3& axis) const {
    if (axis[2] >= -kEps) return std::numeric_limits<double>::infinity();
    return (-pt[2] - cfg_.min_altitude_m) / (-axis[2]);
}

// 六个判据：速度包线 → 加速度包线 → 倾角 → 拉力 → 几何 → σ̇。
// 按顺序查，命中的第一条即为失败原因，后面不再查。
CandidateResult Basket::judge(double sigma_max_rad, const Vec3& vh,
                              const Vec3& ah, double R, const Vec3& pt,
                              const Vec3& vt) const {
    CandidateResult r;
    // 由交接速度和加速度反解推力（弹轴）
    r.sol = resolver_.solveThrust(vh, ah);

    // 判据 1：交接速度不能超过平台最大速度
    if (norm(vh) > cfg_.vehicle.max_speed + kEps) {
        r.why = HandoverReject::Speed;
    // 判据 2：交接加速度不能超过平台最大加速度
    } else if (norm(ah) > cfg_.vehicle.max_accel + kEps) {
        r.why = HandoverReject::Accel;
    // 判据 3：反解触发倾角饱和，即所需倾角超过 max_tilt
    } else if (r.sol.tilt_clipped) {
        r.why = HandoverReject::Tilt;
    // 判据 4：反解触发推力截断，即所需拉力超过 max_thrust
    } else if (r.sol.thrust_clipped) {
        r.why = HandoverReject::Thrust;
    // 判据 5：交接距离超出几何可行区间 [r_capture_min, 离地约束上界]，
    // 即目标太低时任何 R 都会把交接点压到最低离地高度以下
    } else if (R < cfg_.r_capture_min - kEps ||
               R > maxRangeByAlt(pt, r.sol.axis) + kEps) {
        r.why = HandoverReject::Geometry;
    // 判据 6：交接时刻视线角速率 σ̇ 不能超过导引头跟踪上限
    } else if (sigmaDot(vh, vt, r.sol.axis, R) > sigma_max_rad + kEps) {
        r.why = HandoverReject::LosRate;
    // 六条都通过，候选可行
    } else {
        r.ok = true;
    }
    return r;
}

// 修正1的距离调节：σ̇ ∝ 1/R，取满足 σ̇ 限值的最小 R，
// 不超过检测窗顶与离地约束上界。
double Basket::adjustRange(double sigma_max_rad, const Vec3& vh, double R,
                           const Vec3& axis, const Vec3& pt,
                           const Vec3& vt) const {
    // 由 σ̇ = |v_rel × 弹轴| / R = sigma_max 反解出刚好满足限值的 R
    const double need = norm(cross(sub(vh, vt), axis)) / sigma_max_rad;
    // 在当前 R 与窗顶之间取：比当前大（只在越界时被调用），
    // 同时不超过检测窗顶与精确离地约束上界
    return std::min({std::max(need, R), cfg_.r_capture_max,
                     maxRangeByAlt(pt, axis)});
}

// 修正2的加速度调节：把弹轴旋到 σ̇ 恰为限值的方向（最小干预），
// 再用 solveThrust 的逆反解所需加速度。
Vec3 Basket::adjustAccel(double sigma_max_rad, const Vec3& vh, double R,
                         const Vec3& axis, const Vec3& vt) const {
    const Vec3 vrel = sub(vh, vt);
    const double vr = norm(vrel);
    if (vr < kEps) return Vec3{0.0, 0.0, 0.0};  // v_rel ≈ 0 时 σ̇ ≈ 0，不会走到这里

    // 目标弹轴方向：与 v_rel 夹角恰为 θ 时 σ̇ 恰为限值（sinθ = σ̇R/|v_rel|）。
    // 当前弹轴与 v_rel 的夹角大于 θ，所以把弹轴向 v_rel 旋到边界上。
    const double s = std::clamp(sigma_max_rad * R / vr, 0.0, 1.0);
    const Vec3 vhat = scaled(vrel, 1.0 / vr);
    // 把当前弹轴分解为沿 v_rel 的分量 c 与垂直分量 perp
    const double c = std::clamp(dot(axis, vhat), -1.0, 1.0);
    Vec3 perp = sub(axis, scaled(vhat, c));
    const double pn = norm(perp);
    Vec3 n_star;
    if (pn < kEps) {
        n_star = vhat;  // 弹轴已与 v_rel 平行
    } else {
        // 旋到边界：n* = v_rel·cosθ + 垂直方向·sinθ
        perp = scaled(perp, 1.0 / pn);
        const double theta = std::asin(s);
        n_star = add(scaled(vhat, std::cos(theta)),
                     scaled(perp, std::sin(theta)));
    }
    // 由目标弹轴反解所需的交接加速度
    return resolver_.accelForAxis(n_star, vh);
}

// 修正3的速度比扫描区间 [k_lo, k_hi]：下限 1.0 是"不慢于目标"的约束，
// 上限受 max_speed 包线约束。
std::vector<double> Basket::speedRatioScan(const Vec3& vt, double k_cur) const {
    const double vt_n = norm(vt);
    // 上限：v_h = k·v_t 不超过 max_speed 的最大 k（目标近乎静止时取 3）
    const double k_hi = vt_n > kEps ? std::min(cfg_.vehicle.max_speed / vt_n, 3.0)
                                    : 3.0;
    // 从 max(1.0, 当前 k) 起步按步长扫到上限
    std::vector<double> ks;
    for (double k = std::max(1.0, std::min(k_cur, k_hi));
         k <= k_hi + 1e-9; k += kSpeedStep) {
        ks.push_back(std::min(k, k_hi));
    }
    return ks;
}

// 把最终判定结果填入诊断输出（每个字段对应 HandoverDiagnostics 的一项）。
void Basket::fillDiag(const Vec3& vh, const Vec3& ah, double R, const Vec3& vt,
                      const CandidateResult& result, int step,
                      HandoverDiagnostics* d) const {
    // 倾角：弹轴与竖直向上（NED 下 (0,0,-1)）的夹角
    const double tilt = angleBetween(result.sol.axis, Vec3{0.0, 0.0, -1.0});

    d->axis = result.sol.axis;             // 弹轴（反解的推力方向）
    d->range_m = R;                        // 交接距离
    d->los_elevation_deg =
        -std::asin(std::clamp(result.sol.axis[2], -1.0, 1.0)) * kRad2Deg;
    d->closing_speed_mps = dot(sub(vh, vt), result.sol.axis);
    // R ≤ 0 时 σ̇ 无定义（提前返回的几何失败路径），置零不上报数值
    d->sigma_dot_deg_s =
        R > kEps ? sigmaDot(vh, vt, result.sol.axis, R) * kRad2Deg : 0.0;
    d->tilt_deg = tilt * kRad2Deg;
    d->thrust_n = result.sol.thrust;
    // 裕度 = 限值 − 实际值，负值即越界量
    d->tilt_margin_deg = cfg_.vehicle.max_tilt_deg - d->tilt_deg;
    d->accel_margin = cfg_.vehicle.max_accel - norm(ah);
    d->speed_margin = cfg_.vehicle.max_speed - norm(vh);
    d->fov_margin_deg = cfg_.half_fov_deg;  // 目标由构造落在视轴上
    d->reason = result.ok ? HandoverReject::None : result.why;
    d->candidate_index = step;
}

bool Basket::contains(Vec3 m_pos, Vec3 m_vel, Vec3 m_accel, Vec3 m_zaxis,
                      const TargetState& tgt,
                      const HandoverPoint& hp) const {
    (void)m_zaxis;  // 保留形参兼容旧调用；视轴/捕获几何的逐拍判定已移至
                    // Guidance 跟随确认段（到达后再持续保持一段时间）
    if (!tgt.valid || !hp.feasible) return false;
    // 到达规划交班点：位置差在容差盒内才允许进入跟随确认段，
    // 避免刚进检测距离窗顶（远早于规划点）就切换
    if (norm(sub(m_pos, hp.pos)) > cfg_.tol_pos_m) return false;
    // 速度一致性：|弹速 − 交接速度| 须在容差内。发夹弯（末端速度反向）
    // 去程会穿过位置容差球，但速度还没转过来——速度门限把到达判定
    // 钉在轨迹真正的终点
    if (norm(sub(m_vel, hp.vel)) > cfg_.tol_vel_m) return false;
    // 加速度一致性：|弹加速度 − 交接加速度| 须在容差内。设计交班点
    // accel=0——封死位置速度碰巧重合、但正沿别的曲线穿点（大机动中）
    // 的状态族：只有沿规划轨迹平滑到达的弹，末端加速度才≈0
    if (norm(sub(m_accel, hp.accel)) > cfg_.tol_accel_m_s2) return false;
    const Vec3 los = sub(tgt.pos, m_pos);
    const double range = norm(los);
    if (range < cfg_.r_capture_min - cfg_.tol_pos_m ||
        range > cfg_.r_capture_max + cfg_.tol_pos_m) {
        return false;
    }
    return true;
}

// 判断是否需要重规划 需要-true 不需要-false
bool Basket::needReplan(const HandoverPoint& hp, const TargetState& tgt,
                        double dt) const {
    // 目标不可用或当前交班点本就不可行：一律视为需要重规划
    if (!tgt.valid || !hp.feasible) return true;
    // 同基准比较：hp 对应绝对交班时刻 T*，now 用剩余时间 (t_h − dt)
    // 重算同一 T* 的交班点。目标匀速飞行时两次预测重合、差值为零，
    // 只有预测失配（机动/估计跳变）才会拉开距离。
    const double t_remain = hp.t_h - dt;
    if (t_remain <= 0.0) return true;  // 已过交班时刻，旧轨迹作废
    const HandoverPoint now = compute(tgt, t_remain);
    if (!now.feasible) return true;
    const double delta = norm(sub(now.pos, hp.pos));

    // 与门双门限，语义解耦（2026-11-02 定案）：
    // ① 噪声门——估计噪声引起的 hp 跳动（量级 ~σ）不触发重规划，
    //    统计上即跟踪里的门控，避免"估计未收敛就反复重规划"的风暴。
    //    σ 随时域增长是合理的：τ 大时观测噪声与模型失配已不可分，
    //    压低门限只会买到无效重规划风暴。
    if (delta <= predSigma(tgt, t_remain)) return false;
    // ② 任务门——交班点偏移须超出捕获几何的容忍度才有重规划收益：
    //    横向取交接距离 × tan(半视场)（机动引起的交班点横移若仍落在
    //    视场内，重规划不换结果），量纲米、与剩余时间无关；下限保留
    //    replan_shift_min_m 防低速目标门限塌零。
    const double R_eff =
        cfg_.r_capture_nominal > 0.0
            ? cfg_.r_capture_nominal
            : cfg_.r_capture_max * cfg_.capture_discount;
    const double mission_gate =
        std::max(cfg_.replan_shift_min_m,
                 R_eff * std::tan(cfg_.half_fov_deg * kDeg2Rad));
    return delta > mission_gate;
}

}  // namespace midcourse::planner
