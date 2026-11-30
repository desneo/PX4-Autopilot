// 轨迹规划：五次多项式位置规划。
//
// 三轴各自独立取 5 阶多项式（6 个系数），由两端的位置/速度/加速度共 6 个
// 约束唯一确定，闭式求解。
// 时长 T 由外层给定（与交接时刻 t_h 同义），本层不搜索——否则形成
// "定 T → 预测目标 → 回改 T" 的循环依赖。
#pragma once

#include <array>
#include <vector>
#include "midcourse/planner/attitude.h"
#include "midcourse/planner/vehicle.h"
#include "midcourse/types.h"

namespace midcourse::planner {

// 全程校验的越界原因。外层据此区分"加长 T 能修好"与"加长 T 也没用"。
enum class Violation : int {
    None = 0,
    Speed,     // 水平速度越界
    Climb,     // 爬升越界
    Descent,   // 下降越界
    Accel,     // 加速度越界
    Attitude,  // 推力或倾角饱和
    Altitude,  // 航迹低于最低离地高度（NED 下高度 = −z）
    Duration,  // T ≤ 0 或超过 t_max
};

// 一条已规划完成的参考轨迹（单次或分段五次多项式，NED）。
// 每段保存原多项式时间偏置，因此可以无损截取旧轨迹作为重规划冻结段。
class Trajectory {
public:
    // 获得轨迹开始执行后 t 时刻的状态；末段之后按末段多项式自然外推。
    PlanState state_at(double t) const;

    // 保留 prefix 在 [prefix_start, prefix_start+prefix_duration] 的旧轨迹，
    // 再拼接 suffix。prefix 可以是单段，也可以是此前的拼接轨迹。
    static Trajectory stitch(const Trajectory& prefix, double prefix_start,
                             double prefix_duration, const Trajectory& suffix);

    double duration() const { return T_; }
    // 全程校验结果：Duration 之外的越界由采样得到
    bool feasible() const { return feasible_; }
    double violation_time() const { return violation_t_; }
    Violation violation() const { return violation_; }
    // 全程采样顺带记录的峰值（评价函数用，免去二次全轨迹重采样）：
    // v_peak 为 |v| 三维范数峰值，a_peak 为 |a| 峰值；stitch 拼接取两段
    // 最大值（prefix 的峰值取自整段而非保留窗口，可能略高估——方向上
    // 偏保守，只会让拼接候选在代价比较中略微吃亏，不影响可行性）
    double v_peak() const { return v_peak_; }
    double a_peak() const { return a_peak_; }

private:
    friend class Planner;  // 单段轨迹仅由 Planner 生成

    struct Segment {
        std::array<double, 6> cx{}, cy{}, cz{};  // 三轴升幂系数
        double time_offset = 0.0;  // 系数求值时的原轨迹时间偏置 s
        double duration = 0.0;     // 本段在执行轨迹中的时长 s
    };

    std::vector<Segment> segments_{};
    double T_ = 0.0;                            // 执行总时长 s
    bool feasible_ = false;
    double violation_t_ = 0.0;                  // 首个越界时刻 s
    Violation violation_ = Violation::Duration;  // 未规划过的轨迹按时长不可行
    double v_peak_ = 0.0;                       // |v| 峰值（采样顺带记录）
    double a_peak_ = 0.0;                       // |a| 峰值（采样顺带记录）
};

class Planner {
public:
    struct Config {
        // 平台限速与加速度上限：与交班区、姿态反解共用同一份车体模型
        VehicleConfig vehicle;
        double min_altitude_m = 0.0;  // 航迹全程最低离地高度 m（0=不校验）；
                                      // 五次多项式在长 T + 初速下沉时会先
                                      // 冲向下再拉回，不校验会撞地
    };

    explicit Planner(Config cfg);

    // 给定起点状态、终点状态与时长 T 求解三轴五次多项式，并对 [0, T]
    // 全程采样校验（速度、爬升下降、加速度、推力倾角、离地高度）。
    // T ≤ 0 时不解系数，直接返回 violation = Duration。
    Trajectory plan(const PlanState& s0, const PlanState& s1, double T) const;

    const Config& config() const { return cfg_; }

private:
    Config cfg_;
    // 姿态反解器：与交班区共用同一份车体配置，校验推力/倾角饱和
    AttitudeResolver resolver_;
};

}  // namespace midcourse::planner
