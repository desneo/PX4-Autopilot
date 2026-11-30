// 顶层中制导律：对外唯一入口。
//
// 数据流（2026-10-20 方案，估计/制导拆分后）：
//   目标估计由独立组件 midcourse::estimator::TargetEstimator 完成
//   本类直接消费其输出 TargetState：
//                      TargetState
//                          │
//              Guidance::search* ──> Basket.compute(tgt, t_h)
//                                   + Planner.plan(s0, hp, t_h)
//                                   两种策略：遇可行即停 / 全评取代价最优
//                          │
//              Trajectory.state_at(t) ──> 参考 pos/vel/accel
//                    （t 不得超过轨迹时长 T：多项式外推按 t^5 发散，
//                      超时按端点保持）
//                          │
//              AttitudeResolver.resolve ──> 姿态+推力
//                          │
//              Basket.contains 满足? ──> Following：跟随并保持交会几何；
//                                 末端确认后再切 terminal guidance
#pragma once

#include <limits>
#include <utility>

#include "midcourse/planner/attitude.h"
#include "midcourse/planner/basket.h"
#include "midcourse/planner/planner.h"
#include "midcourse/types.h"

namespace midcourse::planner {

// 一次 t_h 搜索的结果
struct SearchResult {
    bool feasible = false;      // 是否存在可行轨迹
    Trajectory traj;            // 选中的轨迹（不可行时为空）
    HandoverPoint hp;           // 对应规划交班点：预计末端捕获位置
    double t_h = 0.0;           // 选中的交接时长 s
};

// 评价函数权重（searchBestByCost 用）
struct CostWeights {
    double w_time = 0.1;    // 交班时长权重（越小越好）
    double w_speed = 2.0;   // 峰值速度权重（越平缓越好）
    double w_accel = 3.0;   // 峰值加速度权重（越平缓越好）
};

class Guidance {
public:
    struct Config {
        // 平台物理包线的唯一配置入口；构造时分发给 Basket/Planner/Resolver。
        VehicleConfig vehicle;
        BasketConfig basket;
        Planner::Config planner;
        Corrector::Config corrector;
        double t_scan_step = 1.0;      // t_h 扫描步长 s
        double t_hi_ratio = 3.0;       // 最长时间与最短时间的倍数
        bool use_cost_search = false;  // false=遇可行即停；true=全评取最优
        CostWeights cost;              // use_cost_search=true 时的评价权重
        double target_invalid_grace_s = 0.5;  // 有效估计可依赖预测维持的最大龄期；
                                               // 仅无真实量测时生效，不是跟随超时
        double replan_min_interval = 0.5;  // 两次重规划最短间隔 s 抑制重规划风暴
        double replan_max_interval = 5.0;  // 失败退避冷却上限 s：连续失败按
                                           // min_interval×2^n 拉长重试间隔，封顶
                                           // 本值；成功或新量测到达时恢复 min_interval
        double replan_stitch_s = 2.5;      // 重规划时继续执行旧轨迹的近端冻结时长 s；
                                           // 仅从冻结末端规划新段，冻结时间计入总交班时域
        double replan_improve_ratio = 0.5; // 估计改善重规划：当前预测不确定度
                                           // σ_pred 降至采纳轨迹时的该比例以下
                                           // → 主动重规划（旧轨迹是用差估计做的）
        double track_gain_k = 0.5;     // 轨迹跟踪位置反馈增益 1/s
        double track_max_corr = 10.0;  // 位置反馈速度修正限幅 m/s
        double recovery_gain_k = 1.0;  // 初始高度恢复：高度误差→爬升速度增益 1/s
        double recovery_margin_m = 2.0;  // 恢复到最低高度之上的余量，防边界抖动
        double recovery_exit_hold_s = 0.5;  // 高度与垂直速度连续满足后再启动规划
        double follow_gain_k = 0.15;   // 跟随段位置修正增益 1/s
                                       //（0.15：平衡 IMM 估计噪声敏感度与收敛）
        double follow_filter_a = 0.3;  // 跟随段锚点误差一阶低通系数
                                       //（削 IMM 量测跳变，每拍 err += a·(err_raw−err)）
        double follow_vel_tau_s = 1.0; // 跟随段目标速度低通时间常数 s：
                                       // IMM 2 Hz 估计噪声（σ≈9 m/s）若直接进
                                       // v_h = speed_ratio×vel，指令 ±10 m/s 摆动，
                                       // 平台反复加减速、推力方向（视轴）摇摆，
                                       // 跟随段视线角无法收敛；τ≈1 s 滤平，
                                       // 残余偏差由锚点误差环（6.7 s 时常）吸收
        double confirm_boresight_deg = 5.0;  // 末端确认条件：目标离视轴 ≤ 该角度
        double confirm_rate_deg_s = 5.0;     // 末端确认条件：姿态角速率 ≤ 该值
        double confirm_hold_s = 2.0;         // 上述条件持续该时长才确认末端
        bool enable_internal_terminal_confirmation = true;
            // true=库内按上述物理条件自主确认末端接管（默认，机载形态）；
            // false=库内不确认，跟随至外部 notifyHandoverConfirmed()
            // 或几何失效（仿真 Python 侧模拟末制导识别）
    };

    // 一个制导周期的输入。无效量测用 has_* = false 表示
    struct Measurements {
        Vec3 los_meas{0.0, 0.0, 1.0};  // 雷达视线单位向量（NED）
        bool has_los = false;
    };

    struct Output {
        AttitudeCmd attitude_cmd;      // PX4 offboard 姿态+推力
        double eta_seconds = -1.0;     // 预计末端确认时间（秒）；无轨迹/不可估算 -1
        bool terminal_confirmed = false;  // 本拍形成末端接管确认边沿
        bool following = false;        // 本拍处于跟随段（外部交班决策的使能门）
        bool recovering = false;       // 本拍处于初始高度恢复段（不调用规划器）
        HandoverPoint handover_point;  // 规划交班点：预计末端捕获位置（调试用）
        Vec3 ref_vel{0.0, 0.0, 0.0};   // 本拍参考速度（NED m/s）
        Vec3 ref_accel{0.0, 0.0, 0.0}; // 本拍参考加速度前馈（NED m/s²）
        // 跟随段确认判据的实时值（调试用，避免外部重算符号/帧歧义）：
        // off_boresight_deg = 目标视线角（机体 −z 视轴与目标方向的夹角）；
        // body_rate_deg_s = 弹轴角速率
        double off_boresight_deg = 0.0;
        double body_rate_deg_s = 0.0;
    };

    explicit Guidance(Config cfg);

    // t_h 从小到大扫描，取第一个满足条件的轨迹
    SearchResult searchFirstFeasible(const PlanState& s0,
                                     const TargetState& tgt) const;

    // t_h 从小到大扫描，按代价取最小者
    SearchResult searchBestByCost(const PlanState& s0,
                                  const TargetState& tgt) const;

    // 一个制导周期（dt 为与上一拍的间隔，s）。
    // curState 为本机当前运动状态；tgtState 为估计器输出的目标状态，
    Output update(const PlanState& curState, const TargetState& tgtState, double dt);

    // 外部决策模式（enable_internal_terminal_confirmation=false）：收到外部
    // 末端接管确认后结束跟随并锁存，之后 update 只输出悬停、不再规划。
    // 仅跟随中可确认成功。
    bool notifyHandoverConfirmed();

    // ---- 调试/可视化只读访问（仿真动画叠加期望轨迹用）----
    bool hasTraj() const { return has_traj_; }        // 当前是否持有规划轨迹
    Trajectory currentTraj() const { return traj_; }  // 当前规划轨迹副本
    long replanCount() const { return replan_count_; }  // 成功重规划次数

    // 机载诊断快照：阶段、重规划原因、保持计时等内部状态。
    // 只读、无副作用；字段语义见对应实现。
    struct Diagnostics {
        const char* phase = "UNKNOWN";
        bool has_traj = false;
        bool terminal_latched = false;
        long long replan_count = 0;
        long long plan_attempts = 0;
        int replan_fail_streak = 0;
        double hold_s = 0.0;
        double recovery_hold_s = 0.0;
        double plan_sigma = 0.0;
        const char* last_replan_reason = "NONE";
    };
    Diagnostics diagnostics() const;


private:
    // Guidance 顶层阶段：初始高度不足先恢复，再轨迹跟踪、跟随、末端接管。
    // 高度恢复属于阶段调度，Planner 仍只负责给定起终点和时域的轨迹规划。
    enum class Phase {
        AltitudeRecovery,
        TrajectoryTracking,
        Following,
        TerminalConfirmed,
    };

    // 轨迹规划
    SearchResult tryT(const PlanState& s0, const TargetState& tgt,
                      double t_h) const;

    // 追踪时间窗 [t_lo, t_hi]：由弹目距离与目标接近速度解析决定
    std::pair<double, double> catchUpWindow(const PlanState& s0,
                                            const TargetState& tgt) const;

    // 各阶段控制律与转换判据；update 只负责公共时序和阶段分发。
    Output updateAltitudeRecovery(const PlanState& curState, double dt,
                                  Output out);
    Output updateTrajectoryTracking(const PlanState& curState,
                                    const TargetState& tgtState, double dt,
                                    Output out);
    Output updateFollowing(const PlanState& curState,
                           const TargetState& tgtState, double dt, Output out);
    Output updateTerminalConfirmed(Output out) const;
    Output updateInvalidTarget(const TargetState& tgtState, Output out);

    // 所有阶段转换的统一入口；跟随阶段另需用当前状态初始化滤波和几何。
    static const char* phaseName(Phase phase);
    void enterPhase(Phase next);
    void enterFollowing(const PlanState& curState, const TargetState& tgtState);
    void applyFollowCommand(const PlanState& curState,
                            const TargetState& tgtState, double dt,
                            Output& out);

    // 重规划；返回本拍是否采纳了新轨迹。
    bool replanIfNeeded(const PlanState& s0, const TargetState& tgt);

    // 跟随状态时的指令计算（指令速率限幅基准为上一拍指令 v_cmd_prev_，
    // 进入跟随瞬间以弹实际速度播种保证指令连续）。a_cmd 非空时输出
    // 本拍参考速度对应的前馈加速度。
    Vec3 followVelocity(const Vec3& m_pos, const Vec3& tgt_pos,
                        const Vec3& tgt_vel, double dt,
                        Vec3* a_cmd = nullptr);

    Config cfg_;
    Basket basket_;
    Planner planner_;
    AttitudeResolver resolver_;
    Corrector corrector_;

    bool started_ = false;        // 首拍阶段选择：仅初始高度越界进入恢复
    double recovery_hold_t_ = 0.0;  // 恢复退出条件已连续满足的时长 s
    bool has_traj_ = false;
    Phase phase_ = Phase::TrajectoryTracking;
    Trajectory traj_;
    long replan_count_ = 0;   // 成功重规划次数（replanIfNeeded 采纳新轨迹时递增）
    // 跟随段确认状态：contains 到达后进入 Following；自主模式按物理判据
    // 持续确认，外部模式由 notifyHandoverConfirmed() 结束；无跟随超时。
    double hold_t_ = 0.0;        // 自主模式末端确认条件已持续时长 s
    Vec3 axis_follow_{0.0, 0.0, 0.0};  // 到达时刻的交接轴（目标在轴上）
    double R_follow_ = 0.0;      // 到达时刻的目标−交班点距离 m
    Vec3 err_filt_{0.0, 0.0, 0.0};    // 锚点误差低通值
    Vec3 v_cmd_prev_{0.0, 0.0, 0.0};  // 上一拍跟随速度指令（速率限幅基准）
    Vec3 vel_filt_{0.0, 0.0, 0.0};    // 目标速度低通值
    Vec3 axis_prev_{0.0, 0.0, 0.0};    // 上一拍弹体轴（角速率估算用）
    bool have_axis_prev_ = false;
    double traj_t_ = 0.0;     // 当前轨迹已执行时长 s
    double t_total_ = 0.0;    // 任务累计时间 s（重规划冷却计时）
    double last_replan_t_ = -1e9;  // 上次重规划时刻（任务时间）
    int replan_fail_streak_ = 0;   // 连续重规划失败次数：驱动失败退避
                                   // （间隔 min×2^n，封顶 replan_max_interval）
    double last_tgt_age_s_ = std::numeric_limits<double>::infinity();
                                   // 上拍目标龄期：龄期回落 = 新量测到达，
                                   // 重置失败退避（目标状态真有变化，立即恢复快速重试）
    double plan_sigma_ = 0.0;   // 采纳当前轨迹时的预测不确定度 σ_pred(t_h)
                                //（0=未知，估计改善重规划不生效）
    long long plan_attempts_ = 0;  // 实际进入搜索的规划尝试次数
    const char* last_replan_reason_ = "NONE";  // 最近一次重规划判定原因
    HandoverPoint hp_{};
    double last_invalid_dbg_t_ = -10.0;  // 无效目标悬停打印的限频基准（任务时间）
};

}  // namespace midcourse::planner
