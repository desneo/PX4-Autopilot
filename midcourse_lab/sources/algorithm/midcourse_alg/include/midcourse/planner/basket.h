// 交班区（handover basket）：交班点生成、进区判断、重规划触发。
//
// 定义（2026-10-22 讨论定案）：
//  - 交接速度 = speed_ratio × 目标速度矢量（同向放大，默认 1.05）；
//  - 交接加速度默认零；判据不满足时按"距离 → 加速度 → 速度"的顺序调节；
//  - 姿态由 AttitudeResolver 的动力学反解（solveThrust）得出，
//    反解完成后弹轴（视轴）= 机体 −z = 推力方向，视线方向即弹轴方向，
//    不是独立参数；
//  - 交接距离 R 是唯一几何自由度，取值范围即导引头检测距离窗。
#pragma once

#include <cmath>
#include <vector>

#include "midcourse/planner/vehicle.h"
#include "midcourse/planner/attitude.h"
#include "midcourse/types.h"

namespace midcourse::planner {

// 预测不确定度传播：σ(t)=√(σ_pos²+t²·σ_vel²)。
// Basket 重规划噪声门与 Guidance 估计改善触发共用同一口径（单一数据源），
// 不允许两处各写一份公式。
inline double predSigma(const TargetState& tgt, double t) {
    return std::sqrt(tgt.sigma_pos * tgt.sigma_pos +
                     t * t * tgt.sigma_vel * tgt.sigma_vel);
}

struct BasketConfig {
    // ---- 导引头能力（决定交接距离窗与 σ̇ 判据）----
    double half_fov_deg = 10.0;      // 半视场，交接时目标必须在视轴附近
    double r_capture_min = 50.0;     // 目标检测距离下限 m
    double r_capture_max = 1000.0;   // 目标检测距离上限 m
    double r_capture_nominal = -1.0; // 标称交接距离 m；>0 时显式指定
    double capture_discount = 0.7;   // 未显式指定标称距离时的兼容回退：
                                     // R = r_capture_max × 折扣；
                                     // σ̇ 不满足时在窗内向上调
    double sigma_dot_max_deg_s = 5.0;  // 视线角速率上限 deg/s

    // ---- 交接速度 ----
    double speed_ratio = 1.05;   // 交接速度 = ratio × 目标速度（同向）【待标定】

    // ---- 几何约束 ----
    double min_altitude_m = 50.0;  // 交接点最低离地高度 m【值待标定】

    // ---- 平台能力（与姿态反解共用同一份车体模型）----
    VehicleConfig vehicle;

    // ---- 验收容差（容差盒半宽）----
    double tol_pos_m = 5.0;          // 位置容差【值待标定】
    double tol_vel_m = 20.0;         // 速度容差：|弹速 − 交接速度| 超过此值
                                     // 不算到达——防止发夹弯去程穿过位置
                                     // 容差球时误触发（此时速度方向还没转过来）
    double tol_accel_m_s2 = 5.0;     // 加速度容差：|弹加速度 − 交接加速度|
                                     // 超过此值不算到达——封死"位置速度碰巧
                                     // 相同但正沿别的曲线穿点"的状态族
                                     //（设计交班点 accel=0，即要求 |a| 小）
    double tol_angle_deg = 2.0;      // 指向容差【值待标定】

    // ---- 重规划 交班点漂移超过一定的值触发重规划----
    // 触发 = 与门：δ > 噪声门 σ_pred(t_remain)，且 δ > 任务门
    // max(replan_shift_min_m, R_eff·tan(半视场))；实现见 needReplan。
    // 2026-11-02 起不再含 α·|v_t|·t 项：它本质是速度估计质量判据，
    // 已由 Guidance 的估计改善触发（replan_improve_ratio）覆盖。
    double replan_shift_ratio = 0.15;  // 【已停用】保留字段兼容旧配置
    double replan_shift_min_m = 150.0;  // 任务门下限：防低速目标门限塌零
};

// 交班点判定结果：不满足的第一条约束。
enum class HandoverReject : int {
    None = 0,   // 可行
    NoTarget,   // 目标估计不可用
    Tilt,       // 所需倾角越界（反解触发倾角饱和）
    Thrust,     // 所需拉力越界（反解触发推力截断）
    Speed,      // 速度越出包线
    Accel,      // 加速度越界
    LosRate,    // 视线角速率超限
    Geometry,   // 几何不可行：交接点低于最低离地高度
};

// 交班点：planner 的末端状态，只放下游真正需要的量。
struct HandoverPoint {
    Vec3 pos{0.0, 0.0, 0.0};
    Vec3 vel{0.0, 0.0, 0.0};
    Vec3 accel{0.0, 0.0, 0.0};
    bool feasible = false;
    double t_h = 0.0;  // 计算时使用的交接时长 s（needReplan 据此推剩余时间）
};

// 判据结果：ok = 全部通过；不通过时 why 是首个违反的约束，
// sol 始终带出反解结果（供调节链与诊断使用）。
struct CandidateResult {
    bool ok = false;
    HandoverReject why = HandoverReject::None;
    ThrustSolution sol;
};

// 交班诊断：派生量与裕度，只用于调参和不可行排查，不进插件契约。
// 与 HandoverPoint 分开，是为了让对外契约保持稳定。
struct HandoverDiagnostics {
    // ---- 几何与动力派生 ----
    Vec3 axis{0.0, 0.0, -1.0};        // 弹轴 = 推力方向（反解结果）
    double range_m = 0.0;             // 交接距离 R
    double los_elevation_deg = 0.0;   // 弹轴仰角（相对地平线）
    double closing_speed_mps = 0.0;   // 接近速度 = (v_h − v_t)·axis；v_h 与 v_t 同向，
                                     // 弹轴近竖直时该值恒 ≈ 0（交班即纯跟踪，接近由末端建立）
    double sigma_dot_deg_s = 0.0;     // 交接时刻视线角速率
    double tilt_deg = 0.0;            // 交接所需倾角
    double thrust_n = 0.0;            // 交接所需拉力

    // ---- 裕度（负值表示已越界）----
    double tilt_margin_deg = 0.0;
    double accel_margin = 0.0;   // m/s²
    double speed_margin = 0.0;   // m/s
    double fov_margin_deg = 0.0;

    // ---- 判定 ----
    HandoverReject reason = HandoverReject::None;
    int candidate_index = -1;  // -1 几何提前返回 / 0 默认 / 1 调 R / 2 调加速度 / 3 调速度
};

class Basket {
public:
    explicit Basket(BasketConfig cfg);

    // 由目标估计状态生成交班点（不要诊断信息，等价于传 diag = nullptr）。
    // t_h：预计交接时长 s，目标位置按匀速外推到交班时刻后再计算。
    HandoverPoint compute(const TargetState& tgt, double t_h) const;

    // 同上，并经 diag 输出弹轴、交接距离、σ̇、裕度、失败原因等派生量。
    HandoverPoint compute(const TargetState& tgt, double t_h,
                          HandoverDiagnostics* diag) const;

    // 到达判定：是否已到达规划交班点 hp（位置差 ≤ tol_pos_m、速度差
    // ≤ tol_vel_m、加速度差 ≤ tol_accel_m_s2），且目标在捕获距离窗内。
    // 判据锚在 hp 上而非整个捕获窗，避免距离窗顶就提前进入跟随段；速度
    // 门限防止发夹弯去程以反向速度穿过位置容差球时误触发；加速度门限封
    // 死"位置速度碰巧重合但正沿别的曲线穿点"的状态族。视轴/捕获几何的
    // 逐拍保持由 Guidance 跟随确认段负责（m_zaxis 形参保留兼容，不再使用）。
    bool contains(Vec3 m_pos, Vec3 m_vel, Vec3 m_accel, Vec3 m_zaxis,
                  const TargetState& tgt, const HandoverPoint& hp) const;

    // 同基准重规划判断：hp 是 dt 秒前用 t_h 算出的交班点（对应绝对
    // 交班时刻 T* = 当时时刻 + t_h）；now 用剩余时间 (t_h − dt) 重算
    // 同一 T* 的交班点，位置差超过阈值 → 预测失配，需要重规划。
    // 目标匀速飞行时两次预测重合，不会误触发。
    bool needReplan(const HandoverPoint& hp, const TargetState& tgt,
                    double dt) const;

    const BasketConfig& config() const { return cfg_; }

private:
    // ---- 判据与调节链各步骤（实现见 basket.cpp），均直接作用于
    // 交接速度 vh、交接加速度 ah、交接距离 R 三个量 ----
    // 六个判据：速度包线 → 加速度包线 → 倾角 → 拉力 → 几何 → σ̇。
    CandidateResult judge(double sigma_max_rad, const Vec3& vh,
                          const Vec3& ah, double R,
                          const Vec3& pt, const Vec3& vt) const;
    // R 的精确离地约束上界：交班高度 = 目标高度 + R·axis_z ≥ 最低高度。
    // 弹轴向上（axis_z<0）时有限；水平或向下时不因该约束压缩距离。
    double maxRangeByAlt(const Vec3& pt, const Vec3& axis) const;
    // 候选1的距离调节：取满足 σ̇ 限值的最小 R（不超过窗顶与离地约束）。
    double adjustRange(double sigma_max_rad, const Vec3& vh, double R,
                       const Vec3& axis, const Vec3& pt, const Vec3& vt) const;
    // 候选2的加速度调节：把弹轴旋到 σ̇ 边界，逆解所需加速度。
    Vec3 adjustAccel(double sigma_max_rad, const Vec3& vh, double R,
                     const Vec3& axis, const Vec3& vt) const;
    // 候选3的速度比扫描区间 [1.0, min(max_speed/|v_t|, 3)]。
    std::vector<double> speedRatioScan(const Vec3& vt, double k_cur) const;
    // 把最终判定结果填入诊断输出。
    void fillDiag(const Vec3& vh, const Vec3& ah, double R, const Vec3& vt,
                  const CandidateResult& result, int step,
                  HandoverDiagnostics* d) const;

    BasketConfig cfg_;
    // 姿态反解器：持有同一份车体配置，供判据/调节/诊断反解推力使用
    AttitudeResolver resolver_;
};

}  // namespace midcourse::planner
