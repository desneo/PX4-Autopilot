// 中制导公共类型：库内部一律 NED 坐标系（与契约一致），z-up 转换只发生
// 在仿真适配层。命名空间 midcourse 根层：planner 与 estimator 两个子域
// 共享的数学与状态类型。
#pragma once

#include <array>

namespace midcourse {

// ---- 固定维度小矩阵工具（9x9 / 3x3，行主序；源自估计栈，planner 亦用 Vec3i） ----
using Vec9 = std::array<double, 9>;
using Mat9 = std::array<double, 81>;
using Vec3i = std::array<double, 3>;
using Mat3 = std::array<double, 9>;

// 通用 3 维向量（与 IMM 的 Vec3i 同型，统一别名便于业务层阅读）
using Vec3 = Vec3i;

// 姿态四元数（w, x, y, z），约定为单位四元数、表示机体 -> NED 的旋转。
// 姿态计算与输出统一用它；欧拉角只在对拍/显示时由它反算。
struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// IMM 融合输出的目标状态（estimator 产出，planner 消费）
struct TargetState {
    Vec3 pos{0.0, 0.0, 0.0};
    Vec3 vel{0.0, 0.0, 0.0};
    Vec3 accel{0.0, 0.0, 0.0};  // 含重力偏置（IMM 模型无重力先验）
    bool valid = false;         // 已初始化且状态数值有限，不表示刚有量测
    double age_s = 0.0;         // 距最近真实量测的龄期；valid=false 时不使用
    // 估计不确定度（√tr(P_pos) / √tr(P_vel)，m / m/s；0=完全可信）。
    // needReplan 据此抬高漂移阈值：预测交班点不确定度
    // σ(t)=√(σ_pos²+t²·σ_vel²) 之内的"漂移"不可信，不重规划
    double sigma_pos = 0.0;
    double sigma_vel = 0.0;
};

// 规划/参考用运动状态（不含不确定度标记）
struct PlanState {
    Vec3 pos{0.0, 0.0, 0.0};
    Vec3 vel{0.0, 0.0, 0.0};
    Vec3 accel{0.0, 0.0, 0.0};
};

}  // namespace midcourse
