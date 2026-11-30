// 姿态反解（AttitudeResolver）+ 雷达 LOS 位置修正（Corrector）。
//
// 设计输入（2026-10-20 讨论定案）：
//  - 姿态、加速度、速度三者经动力学耦合：已知任意两个，第三个由
//    动力学/运动学唯一反解；
//  - 导弹固连在四旋翼中心轴、竖直向上，机体姿态即弹轴指向，无独立
//    舵面；
//  - 末端修正的对象是位置不是姿态：雷达 LOS 误差映射为参考轨迹的
//    位置偏移 Δp(t)，修正过程中姿态变化是副产物；Δp 随时间收敛、
//    交班时刻归零，保证末端速度/加速度/姿态仍为名义值。
#pragma once

#include "midcourse/planner/vehicle.h"
#include "midcourse/types.h"

namespace midcourse::planner {

// 反解输出：期望姿态（单位四元数，机体 -> NED）+ 总拉力（N）。
// 最终走 PX4 offboard 姿态+推力接口（角速率环在 PX4 内部，本库不做控制律）。
// 用四元数是为了避开弹轴接近竖直时的欧拉角奇异；符号规范化为 w ≥ 0，
// 跨拍连续性由调用层与上一拍做点积处理（本类无状态）。
struct AttitudeCmd {
    Quat q;               // 期望姿态，单位四元数
    double thrust = 0.0;  // 总拉力 N
};

// 动力学反解结果：推力方向（NED，单位向量）与总拉力。
struct ThrustSolution {
    Vec3 axis{0.0, 0.0, -1.0};    // 推力方向，NED 单位向量（悬停时竖直向上）
    double thrust = 0.0;          // 总拉力 N
    bool tilt_clipped = false;    // 倾角饱和：方向已被旋回 max_tilt 边界
    bool thrust_clipped = false;  // 推力截断：模长已被压到 max_thrust

    // 是否发生过任一种饱和（判据/校验的统一入口）
    bool clipped() const { return tilt_clipped || thrust_clipped; }
};

class AttitudeResolver {
public:
    using Config = VehicleConfig;

    explicit AttitudeResolver(Config cfg);

    // 由期望速度/加速度反解推力矢量，并完成倾角/推力饱和。
    // 推力矢量 = 质量 ×（期望加速度 − 重力）+ 阻力（见 vehicle.h 的 drag_k）。
    // 本方法只做矢量解，不组装姿态；姿态由 resolve() 在本结果上继续。
    ThrustSolution solveThrust(const Vec3& v_ref, const Vec3& a_ref) const;

    // solveThrust 的逆：已知期望推力方向 axis 与速度 v，反解 |a| 最小的
    // 加速度，使推力矢量恰沿 axis（取 a 在 axis 上分量为零的解）。
    Vec3 accelForAxis(const Vec3& axis, const Vec3& v_ref) const;

    // 已知期望速度/加速度，由四旋翼动力学反解姿态与推力：
    // 内部先调 solveThrust 得推力方向，再补最小滚转组装四元数。
    // 机体系取 PX4 的 FRD 约定：z 轴朝下、推力沿机体 −z，弹轴（视轴）与
    // 推力同向，因此弹轴 = 机体 −z；悬停时输出单位四元数。
    // 滚转取"最小滚转"——机体 x 轴取水平参考在垂直于机体 z 平面内的
    // 投影，机臂尽量保持水平，不主动消耗偏航力矩。
    // 注：速度水平分量过零时参考方向在"速度投影"与"正北"之间切换，
    // 会造成绕机体 z 的 π 跳变；弹轴不动，中制导无影响，属已知行为。
    AttitudeCmd resolve(const Vec3& v_ref, const Vec3& a_ref) const;

    const Config& config() const { return cfg_; }

private:
    Config cfg_;
};

// 雷达 LOS 误差 → 参考轨迹位置偏移
class Corrector {
public:
    struct Config {
        double gain = 1.0;           // 视线误差 → 位置偏移映射增益【待标定】
        double convergence_k = 1.0;  // Δp 收敛速率 1/s【待标定】
    };

    explicit Corrector(Config cfg);

    // los_meas / los_expect：单位视线向量（NED，弹轴系转换在调用层完成）；
    // t / T：当前时刻 / 规划总时长。返回位置偏移 Δp（NED），
    // 满足 |Δp| 随 (T − t) 收敛，t = T 时为 0
    Vec3 offset(const Vec3& los_meas, const Vec3& los_expect,
                double t, double T) const;

    const Config& config() const { return cfg_; }

private:
    Config cfg_;
};

}  // namespace midcourse::planner
