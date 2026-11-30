// 中制导领域诊断事件：字段名与语义集中在此，业务代码只负责填值。
//
// 输出为单行 key=value，由 midcourse/diag_log.h 统一加信封与 sink。
// 该头不安装、不属于对外契约；后续切换为机载 sink 时无需改调用点。
#pragma once

#include <cstddef>
#include <string>

#include "algorithm/midcourse_alg.h"
#include "midcourse/types.h"

namespace midcourse::facade::log {

struct Snapshot {
    // 生命周期与调用节律
    bool cfg_ok = false;
    bool tgt_ok = false;  // 本拍目标估计 valid
    bool upd_ok = false;
    long long call_no = 0;
    double dt_cfg = 0.0;
    double dt_act = 0.0;
    double dt_min = 0.0;
    double dt_max = 0.0;
    int dt_miss = 0;

    // 阶段
    const char* phase = "UNKNOWN";
    bool has_traj = false;
    bool following = false;
    bool recovering = false;
    bool terminal_latched = false;
    double hold_s = 0.0;
    double recovery_hold_s = 0.0;

    // 目标质量与原始高度
    bool tgt_valid = false;
    bool tgt_new = false;
    bool tgt_sigma_known = false;
    double tgt_age_s = 0.0;
    double tgt_sigma_pos = 0.0;
    double tgt_sigma_vel = 0.0;
    long long tgt_ts = 0;

    // 位置/速度（NED，m / m/s）
    midcourse::Vec3 ego_pos{};
    midcourse::Vec3 ego_vel{};
    midcourse::Vec3 tgt_pos{};
    midcourse::Vec3 tgt_vel{};
    double ego_alt = 0.0;
    double ego_height = 0.0;
    double tgt_alt = 0.0;
    double tgt_height = 0.0;
    double start_alt = 0.0;
    double start_height = 0.0;

    // 规划/交班
    bool hp_feasible = false;
    midcourse::Vec3 hp_pos{};
    double hp_t_h = 0.0;
    double eta_s = -1.0;
    double plan_sigma = 0.0;
    long long replan_count = 0;
    long long plan_attempts = 0;
    int replan_fail_streak = 0;
    const char* replan_reason = "NONE";

    // 指令
    int mode = 0;
    bool velocity_mode = false;
    double thrust_raw = 0.0;
    double thrust_norm = 0.0;
    bool thrust_clamped = false;
    midcourse::Quat q{};
    midcourse::Vec3 v_cmd{};
    midcourse::Vec3 a_cmd{};
    double off_boresight_deg = 0.0;
    double body_rate_deg_s = 0.0;
};

// 配置结果与配置摘要（只在 setConfig 时输出一次）。
void config(const plane::algorithm::MidCourseConfig& cfg, bool ok,
            const std::string& error);

// 估计器初始化与更新失败。
void estimatorInit(bool ok, std::size_t history_n, double dt,
                   const std::string& error);
void estimatorUpdate(bool ok, bool first, const std::string& error);

// 制导调用失败（code 为稳定短码，n 为同码累计次数）。
void plannerError(const char* code, const std::string& error, long long n);

// 外部末端接管确认结果。
void notify(bool ok, const std::string& error);

// 约 1 Hz 的算法状态快照。
void snapshot(const Snapshot& s);

}  // namespace midcourse::facade::log
