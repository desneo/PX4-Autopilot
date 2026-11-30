#pragma once

/** @file midcourse_alg.h
 * @brief 中段制导算法的唯一 C++ 公共接口。
 *
 * 本头只暴露跨模块集成所需的数据与两个 Pimpl 类。算法内部的 IMM、交班区、
 * 轨迹规划、姿态反解和状态机类型均不属于公共 API。本头自包含：除
 * geo_types.h（GeoPoint）外不依赖 common_include 其他头，零第三方依赖。
 *
 * 坐标约定：位置为 WGS84；速度、加速度为本地 NED（参考点 = 起飞点，
 * WGS84 <-> NED 转换由库内部完成）；姿态四元数为机体 -> NED 的
 * [w, x, y, z]。
 *
 * 线程与调用约定：
 *   - 两个对象各自独立、非线程安全；每实例仅供一个调用线程使用；
 *   - TargetEstimator::update 在每次收到新量测时调用；
 *   - MidcoursePlanner::update 须按 MidCourseConfig::update_dt_s 固定
 *     周期调用（算法内时钟按该周期积分，不依据量测时间戳差分推 dt）。
 */

#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "geo_types.h"

#if defined(_WIN32)
#if defined(MIDCOURSE_ALG_BUILD)
#define MIDCOURSE_ALG_API __declspec(dllexport)
#else
#define MIDCOURSE_ALG_API __declspec(dllimport)
#endif
#elif defined(__GNUC__)
#define MIDCOURSE_ALG_API __attribute__((visibility("default")))
#else
#define MIDCOURSE_ALG_API
#endif

namespace plane::model {

/// 本机状态：当前 WGS84 位置 + NED 参考点（起飞点）+ NED 速度。
/// 中段制导内部统一换算到起飞点 NED 系。
struct VehicleState {
    GeoPoint geoPos;    ///< 当前位置（WGS84）
    GeoPoint startPos;  ///< NED 参考点（起飞点，WGS84）
    double vn_m_s = 0.0;  ///< 北向速度（米/秒）
    double ve_m_s = 0.0;  ///< 东向速度（米/秒）
    double vd_m_s = 0.0;  ///< 地向速度（米/秒，向下为正）
};

}  // namespace plane::model

namespace plane::algorithm {

/// 中段制导实际支持的两种控制输出。
enum class MidcourseControlMode {
    VelocityAcceleration,
    Attitude,
};

struct VelocityAccelerationCommand {
    double vn_m_s = 0.0;
    double ve_m_s = 0.0;
    double vd_m_s = 0.0;
    double an_m_s2 = 0.0;
    double ae_m_s2 = 0.0;
    double ad_m_s2 = 0.0;
    std::optional<double> yaw_rad;
};

struct AttitudeCommand {
    std::array<double, 4> quat_body_to_ned{1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> thrust_body{0.0, 0.0, 0.0};
};

struct MidcourseCommand {
    MidcourseControlMode mode = MidcourseControlMode::Attitude;
    std::variant<VelocityAccelerationCommand, AttitudeCommand> value =
        AttitudeCommand{};
};

/// 目标原始量测：WGS84 位置和采样时间戳。
struct TargetMeasurement {
    plane::model::GeoPoint geo;
    std::int64_t timestamp_ms = 0;
};

/// 目标估计状态：WGS84 位置、NED 速度及量测新鲜度。
struct TargetEstimate {
    plane::model::GeoPoint geo;
    double vn_m_s = 0.0;
    double ve_m_s = 0.0;
    double vd_m_s = 0.0;
    bool valid = false;
    std::int64_t timestamp_ms = 0;
    std::int64_t age_ms = -1;
};

/// 中段制导配置。平台限幅三项为必填（由调用方从飞控获取后传入）；
/// 平台质量/最大拉力两项决定推力归一化与动力学模型，默认值为 5kg 平台
/// 标定档，换平台必须覆写；其余为规划式中制导调参项，默认值即仿真验证档。
struct MidCourseConfig {
    // ---- 平台限幅（均须 > 0）----
    double max_horizontal_speed_m_s = 0.0;  ///< 水平速度限幅（合成模长）
    double max_climb_speed_m_s = 0.0;       ///< 垂直上升速度限幅
    double max_descent_speed_m_s = 0.0;     ///< 垂直下降速度限幅
    // ---- 平台标定（均须 > 0）----
    double vehicle_mass_kg = 5.0;  ///< 平台质量 kg（悬停推力 = mass·g0）
    double max_thrust_n = 300.0;   ///< 最大总拉力 N（姿态档推力归一化分母）
    // ---- 基础制导参数 ----
    double v_desired_m_s = 55.0;  ///< 期望速度大小 V_d
    double tau_ff_s = 1.0;        ///< 视线角速率前馈增益（秒）
    double r_min_m = 50.0;        ///< 距离保护（米）
    double cmd_accel_max_m_s2 = 10.0;  ///< 指令加速度上限（米/秒²；0=关闭）
    double update_dt_s = 0.02;         ///< 制导调用周期（秒），主程序须按此固定周期调用 update；算法内时钟一律按该周期积分，不依据目标量测时间戳差分推 dt
    double target_invalid_grace_s = 0.5;  ///< 有效估计可预测维持的最大龄期（秒）
    MidcourseControlMode control_output_mode =
        MidcourseControlMode::Attitude;  ///< 输出模式：姿态+推力 / 速度+加速度前馈
    bool enable_internal_terminal_confirmation = true;
    ///< 末端接管确认来源：true=库内按物理条件自主确认（默认，末端制导确认交接）；
    ///< false=由末端制导/任务层显式调用 notifyHandoverConfirmed()

    // ---- 捕获窗与交班几何（Basket）----
    double half_fov_deg = 15.0;        ///< 导引头半视场角 deg（捕获锥判定）
    double r_capture_min_m = 50.0;     ///< 捕获窗最近距离 m
    double r_capture_max_m = 500.0;    ///< 捕获窗最远距离 m
    double r_capture_nominal_m = 200.0;  ///< 名义交班距离 m
    double capture_discount = 0.7;     ///< 捕获窗回缩系数（防边界抖动）
    double sigma_dot_max_deg_s = 5.0;  ///< 交班时刻视线角速率上限 deg/s
    double speed_ratio = 1.05;         ///< 交班速度比 v_h / |v_t|
    double tol_pos_m = 150.0;          ///< 交班点位置容差 m
    double tol_vel_m = 20.0;           ///< 交班点速度容差 m/s
    double tol_accel_m_s2 = 5.0;       ///< 交班点加速度容差 m/s²
    double min_altitude_m = 10.0;      ///< 航迹与交班点最低离地高度 m（0=不校验）
    // ---- t_h 搜索（粗扫 + 细化两阶段）----
    double t_scan_step = 1.0;          ///< t_h 细扫步长 s
    bool use_cost_search = true;       ///< true=全评取代价最优；false=遇可行即停
    double w_time = 1.0;               ///< 代价权重：交班时长
    double w_speed = 1.0;              ///< 代价权重：速度峰值
    double w_accel = 1.0;              ///< 代价权重：加速度峰值
    // ---- 重规划 ----
    double replan_min_interval = 0.5;  ///< 两次重规划最短间隔 s
    double replan_max_interval = 5.0;  ///< 连续失败退避冷却上限 s（min×2^n）
    double replan_stitch_s = 2.5;      ///< 重规划近端冻结时长 s（指令连续）
    double replan_improve_ratio = 0.5; ///< 估计改善触发重规划的比例
    double replan_shift_ratio = 0.15;  ///< 交班点漂移触发重规划的比例
    double replan_shift_min_m = 150.0; ///< 漂移触发重规划的最小距离 m
    // ---- 轨迹跟踪 ----
    double track_gain_k = 0.5;         ///< 位置反馈增益 1/s
    double track_max_corr = 10.0;      ///< 位置反馈修正限幅 m/s
    // ---- 初始高度恢复 ----
    double recovery_gain_k = 1.0;      ///< 高度误差->爬升速度增益
    double recovery_margin_m = 2.0;    ///< 恢复目标余量 m（防边界抖动）
    double recovery_exit_hold_s = 0.5; ///< 恢复退出前连续满足时长 s
    // ---- 跟随段 ----
    double follow_gain_k = 0.05;       ///< 位置修正增益 1/s
    double follow_filter_a = 0.3;      ///< 锚点误差低通系数
    double follow_vel_tau_s = 1.0;     ///< 目标速度低通时间常数 s
    // ---- 末端确认（enable_internal_terminal_confirmation=true 时生效）----
    double confirm_boresight_deg = 5.0;  ///< 目标离视轴角上限 deg
    double confirm_rate_deg_s = 5.0;     ///< 弹轴角速率上限 deg/s
    double confirm_hold_s = 2.0;         ///< 上述条件持续时长 s

    std::string validate() const {
        if (max_horizontal_speed_m_s <= 0.0)
            return "max_horizontal_speed_m_s 必须 > 0";
        if (max_climb_speed_m_s <= 0.0)
            return "max_climb_speed_m_s 必须 > 0";
        if (max_descent_speed_m_s <= 0.0)
            return "max_descent_speed_m_s 必须 > 0";
        if (!std::isfinite(vehicle_mass_kg) || vehicle_mass_kg <= 0.0)
            return "vehicle_mass_kg 必须为有限正数";
        if (!std::isfinite(max_thrust_n) || max_thrust_n <= 0.0)
            return "max_thrust_n 必须为有限正数";
        if (v_desired_m_s <= 0.0)
            return "v_desired_m_s 必须 > 0";
        if (tau_ff_s < 0.0)
            return "tau_ff_s 必须 >= 0";
        if (r_min_m <= 0.0)
            return "r_min_m 必须 > 0";
        if (cmd_accel_max_m_s2 < 0.0)
            return "cmd_accel_max_m_s2 必须 >= 0";
        if (update_dt_s <= 0.0)
            return "update_dt_s 必须 > 0";
        if (!std::isfinite(target_invalid_grace_s) ||
            target_invalid_grace_s < 0.0) {
            return "target_invalid_grace_s 必须为有限非负数";
        }
        if (control_output_mode != MidcourseControlMode::Attitude &&
            control_output_mode != MidcourseControlMode::VelocityAcceleration) {
            return "control_output_mode 仅支持 Attitude / VelocityAcceleration";
        }
        if (half_fov_deg <= 0.0 || half_fov_deg >= 90.0)
            return "half_fov_deg 必须在 (0, 90) 内";
        if (r_capture_min_m <= 0.0 || r_capture_max_m <= r_capture_min_m)
            return "r_capture 窗口非法";
        if (min_altitude_m < 0.0)
            return "min_altitude_m 必须 >= 0";
        if (t_scan_step <= 0.0)
            return "t_scan_step 必须 > 0";
        if (replan_min_interval <= 0.0 ||
            replan_max_interval < replan_min_interval)
            return "重规划间隔非法";
        if (tol_pos_m <= 0.0)
            return "tol_pos_m 必须 > 0";
        return {};
    }
};

struct MidCourseOutput {
    MidcourseCommand cmd;
    double eta_seconds = -1.0;
    bool following = false;
    bool terminal_confirmed = false;
};

/// 目标状态估计器。实现和全部滤波状态通过 Pimpl 隐藏。
class MIDCOURSE_ALG_API TargetEstimator final {
   public:
    TargetEstimator();
    ~TargetEstimator();

    TargetEstimator(const TargetEstimator&) = delete;
    TargetEstimator& operator=(const TargetEstimator&) = delete;
    TargetEstimator(TargetEstimator&&) noexcept;
    TargetEstimator& operator=(TargetEstimator&&) noexcept;

    /// 用目标历史量测初始化滤波状态；历史须按时间升序。
    /// ned_ref 为本地 NED 参考点（起飞点）：滤波在 NED 进行，输出的
    /// TargetEstimate.geo 经 ned_ref 逆变换回填 WGS84。
    /// update_dt_s 为标称更新周期（秒）。
    /// 数据不足、周期非法、时序非法或重复初始化时返回 false 并由
    /// error 说明原因。
    bool init(const std::vector<TargetMeasurement>& history,
              const plane::model::GeoPoint& ned_ref, double update_dt_s,
              std::string& error);

    /// 一拍估计：当前量测 -> 目标估计状态（含时间戳与龄期）；
    /// 未初始化等非法调用返回 false 并由 error 说明原因。
    bool update(const TargetMeasurement& measurement, TargetEstimate& output,
                std::string& error);

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/// 中段规划与制导器。轨迹、状态机和重规划状态通过 Pimpl 隐藏。
class MIDCOURSE_ALG_API MidcoursePlanner final {
   public:
    MidcoursePlanner();
    ~MidcoursePlanner();

    MidcoursePlanner(const MidcoursePlanner&) = delete;
    MidcoursePlanner& operator=(const MidcoursePlanner&) = delete;
    MidcoursePlanner(MidcoursePlanner&&) noexcept;
    MidcoursePlanner& operator=(MidcoursePlanner&&) noexcept;

    /// 初始化配置；任一限幅/参数非法时返回 false 并由 error 说明原因。
    bool setConfig(const MidCourseConfig& config, std::string& error);

    /// 一拍制导：本机状态 + 目标估计状态（来自 TargetEstimator）->
    /// 中段制导输出；未配置等非法调用返回 false 并由 error 说明原因。
    /// 调用频率须等于 config.update_dt_s 对应的固定周期。
    bool update(const plane::model::VehicleState& vehicle,
                const TargetEstimate& target, MidCourseOutput& output,
                std::string& error);

    /// 末端制导/任务层确认目标已被导引头捕获后调用：通知中制导退出
    /// 跟随并锁存末端接管。返回 true 表示本次确认被采纳；false 表示
    /// 当前状态不可确认（如未处于跟随段）或未配置。
    bool notifyHandoverConfirmed(std::string& error);

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace plane::algorithm
