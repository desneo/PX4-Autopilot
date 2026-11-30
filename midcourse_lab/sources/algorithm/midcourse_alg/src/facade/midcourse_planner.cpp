// plane::algorithm::MidcoursePlanner 门面实现：契约类型 -> midcourse 内部
// 类型的翻译、坐标转换（WGS84 <-> NED，参考点 = 起飞点）、拍间 dt 与目标
// 龄期管理、MidCourseConfig -> Guidance::Config 全量映射。
// 只做映射，不含制导算法（算法在 Guidance）。
#include "algorithm/midcourse_alg.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>

#include "mc_log.h"
#include "midcourse/planner/guidance.h"
#include "midcourse/geo_convert.h"
#include "midcourse/types.h"

namespace plane::algorithm {
namespace mlog = midcourse::facade::log;

// 总拉力(N) -> PX4 归一化推力的换算分母【待标定】：
// 近似取悬停推力 = mass * g0（与 VehicleConfig 默认值一致），
// 实测平台标定后替换为真实最大推力。
inline constexpr double kThrustNormalizeN = 25.0 * 9.80665;

namespace {

// MidCourseConfig（契约，全量调参项）-> Guidance::Config（内部）。
// 平台质量/阻力/最大拉力/最大倾角为标定档，取 VehicleConfig 默认值，
// 不进契约。
midcourse::planner::Guidance::Config makeGuidanceConfig(
    const MidCourseConfig& c) {
    midcourse::planner::Guidance::Config gc;
    gc.vehicle.max_speed = c.max_horizontal_speed_m_s;
    gc.vehicle.max_climb = c.max_climb_speed_m_s;
    gc.vehicle.max_descent = c.max_descent_speed_m_s;
    gc.vehicle.max_accel = c.cmd_accel_max_m_s2;

    auto& b = gc.basket;
    b.half_fov_deg = c.half_fov_deg;
    b.r_capture_min = c.r_capture_min_m;
    b.r_capture_max = c.r_capture_max_m;
    b.r_capture_nominal = c.r_capture_nominal_m;
    b.capture_discount = c.capture_discount;
    b.sigma_dot_max_deg_s = c.sigma_dot_max_deg_s;
    b.speed_ratio = c.speed_ratio;
    b.min_altitude_m = c.min_altitude_m;
    b.tol_pos_m = c.tol_pos_m;
    b.tol_vel_m = c.tol_vel_m;
    b.tol_accel_m_s2 = c.tol_accel_m_s2;
    b.replan_shift_ratio = c.replan_shift_ratio;
    b.replan_shift_min_m = c.replan_shift_min_m;

    gc.planner.min_altitude_m = c.min_altitude_m;
    gc.t_scan_step = c.t_scan_step;
    gc.use_cost_search = c.use_cost_search;
    gc.cost.w_time = c.w_time;
    gc.cost.w_speed = c.w_speed;
    gc.cost.w_accel = c.w_accel;
    gc.target_invalid_grace_s = c.target_invalid_grace_s;
    gc.replan_min_interval = c.replan_min_interval;
    gc.replan_max_interval = c.replan_max_interval;
    gc.replan_stitch_s = c.replan_stitch_s;
    gc.replan_improve_ratio = c.replan_improve_ratio;
    gc.track_gain_k = c.track_gain_k;
    gc.track_max_corr = c.track_max_corr;
    gc.recovery_gain_k = c.recovery_gain_k;
    gc.recovery_margin_m = c.recovery_margin_m;
    gc.recovery_exit_hold_s = c.recovery_exit_hold_s;
    gc.follow_gain_k = c.follow_gain_k;
    gc.follow_filter_a = c.follow_filter_a;
    gc.follow_vel_tau_s = c.follow_vel_tau_s;
    gc.confirm_boresight_deg = c.confirm_boresight_deg;
    gc.confirm_rate_deg_s = c.confirm_rate_deg_s;
    gc.confirm_hold_s = c.confirm_hold_s;
    gc.enable_internal_terminal_confirmation =
        c.enable_internal_terminal_confirmation;
    return gc;
}

}  // namespace

class MidcoursePlanner::Impl {
   public:
    bool setConfig(const MidCourseConfig& config, std::string& error) {
        error = config.validate();
        if (!error.empty()) {
            mlog::config(config, false, error);
            return false;
        }

        guidance_ = std::make_unique<midcourse::planner::Guidance>(
            makeGuidanceConfig(config));
        cfg_ = config;
        has_last_t_ = false;
        last_t_ms_ = 0;
        target_age_s_ = 0.0;
        configured_ = true;
        has_last_call_tp_ = false;
        snapshot_accum_s_ = 0.0;
        dt_min_ = 0.0;
        dt_max_ = 0.0;
        dt_count_ = 0;
        dt_miss_ = 0;
        call_no_ = 0;
        last_err_code_.clear();
        err_count_ = 0;
        mlog::config(config, true, std::string());
        return true;
    }

    bool update(const plane::model::VehicleState& ego,
                const TargetEstimate& target, MidCourseOutput& out,
                std::string& error) {
        // 真实调用间隔独立测量：内部 dt 仍用配置值，但诊断必须能看出
        // 机载实际调用周期是否一致（WSL/HIL 时基差异会在这里暴露）。
        const auto call_tp = std::chrono::steady_clock::now();
        const double dt_act = has_last_call_tp_
            ? std::chrono::duration<double>(call_tp - last_call_tp_).count()
            : cfg_.update_dt_s;
        last_call_tp_ = call_tp;
        has_last_call_tp_ = true;
        ++call_no_;
        updateCallStats(dt_act);

        if (!configured_ || !guidance_) {
            error = "未 setConfig";
            logError("E_NOT_CONFIGURED", error);
            return false;
        }
        if (has_last_t_ && target.timestamp_ms < last_t_ms_) {
            error = "目标估计时间戳倒退";
            logError("E_TS_BACKWARD", error);
            return false;
        }

        // 拍间隔 dt：恒取主程序调用周期 update_dt_s（时间戳不参与 dt 推导，
        // 避免量测帧 dt=量测周期 + 中间帧 dt=调用周期造成时钟双倍计数）。
        // 调用方须以固定周期调用 update。
        const double dt = cfg_.update_dt_s;
        // 新量测采用估计器报告的初始龄期；复用同一估计时按本拍 dt 累加。
        // 时间戳仅用于判定"是否新量测"与龄期口径，不反推 dt。
        const bool new_measurement =
            !has_last_t_ || target.timestamp_ms != last_t_ms_;
        if (new_measurement) {
            target_age_s_ = target.age_ms >= 0 ? target.age_ms / 1000.0 : 0.0;
        } else {
            target_age_s_ += dt;
        }
        last_t_ms_ = target.timestamp_ms;
        has_last_t_ = true;

        // 本机状态：WGS84 -> NED（参考点 = 起飞点）
        midcourse::PlanState cur_state;
        double ego_ned[3];
        midcourse::geo_to_ned(ego.geoPos, ego.startPos, ego_ned);
        cur_state.pos = {ego_ned[0], ego_ned[1], ego_ned[2]};
        cur_state.vel = {ego.vn_m_s, ego.ve_m_s, ego.vd_m_s};

        // 目标估计状态：位置同样换算到起飞点 NED，速度已是 NED 直填
        midcourse::TargetState targetState;
        double tgt_ned[3];
        midcourse::geo_to_ned(target.geo, ego.startPos, tgt_ned);
        targetState.pos = {tgt_ned[0], tgt_ned[1], tgt_ned[2]};
        targetState.vel = {target.vn_m_s, target.ve_m_s, target.vd_m_s};
        targetState.valid = target.valid;
        targetState.age_s = target_age_s_;

        // 中制导算法
        const midcourse::planner::Guidance::Output gui_result =
            guidance_->update(cur_state, targetState, dt);

        // Guidance::Output -> 契约输出。默认 Attitude + Thrust；配置为
        // VelocityAcceleration 时输出速度设定 + 加速度前馈实验模式。
        if (cfg_.control_output_mode ==
            plane::algorithm::MidcourseControlMode::VelocityAcceleration) {
            plane::algorithm::VelocityAccelerationCommand vc;
            vc.vn_m_s = gui_result.ref_vel[0];
            vc.ve_m_s = gui_result.ref_vel[1];
            vc.vd_m_s = gui_result.ref_vel[2];
            vc.an_m_s2 = gui_result.ref_accel[0];
            vc.ae_m_s2 = gui_result.ref_accel[1];
            vc.ad_m_s2 = gui_result.ref_accel[2];
            out.cmd.mode = plane::algorithm::MidcourseControlMode::
                VelocityAcceleration;
            out.cmd.value = vc;
        } else {
            const midcourse::Quat& q = gui_result.attitude_cmd.q;
            plane::algorithm::AttitudeCommand ac;
            ac.quat_body_to_ned = {q.w, q.x, q.y, q.z};
            ac.thrust_body = {
                0.0, 0.0,
                std::clamp(gui_result.attitude_cmd.thrust / kThrustNormalizeN,
                           0.0, 1.0)};
            out.cmd.mode = plane::algorithm::MidcourseControlMode::Attitude;
            out.cmd.value = ac;
        }
        out.eta_seconds = gui_result.eta_seconds;
        out.following = gui_result.following;
        out.terminal_confirmed = gui_result.terminal_confirmed;
        maybeLogSnapshot(cur_state, targetState, ego, target, gui_result,
                         guidance_->diagnostics(), dt_act, new_measurement);
        return true;
    }

    bool notifyHandoverConfirmed(std::string& error) {
        if (!configured_ || !guidance_) {
            error = "未 setConfig";
            mlog::notify(false, "E_NOT_CONFIGURED");
            return false;
        }
        error.clear();
        const bool ok = guidance_->notifyHandoverConfirmed();
        mlog::notify(ok, ok ? "" : "STATE_OR_MODE");
        return ok;
    }

   private:
    void updateCallStats(double dt_act) {
        if (dt_count_ == 0) {
            dt_min_ = dt_act;
            dt_max_ = dt_act;
        } else {
            dt_min_ = std::min(dt_min_, dt_act);
            dt_max_ = std::max(dt_max_, dt_act);
        }
        ++dt_count_;
        const double limit = std::max(cfg_.update_dt_s, 1e-9) * 1.5;
        if (dt_act > limit) ++dt_miss_;
        snapshot_accum_s_ += dt_act;
    }

    void logError(const char* code, const std::string& error) {
        ++err_count_;
        const auto now = std::chrono::steady_clock::now();
        const bool code_changed = last_err_code_ != code;
        const bool due = now - last_err_log_tp_ >= std::chrono::seconds(1);
        if (!code_changed && !due && err_count_ > 1) return;
        mlog::plannerError(code, error, err_count_);
        last_err_code_ = code;
        last_err_log_tp_ = now;
        err_count_ = 0;
    }

    void maybeLogSnapshot(
        const midcourse::PlanState& cur, const midcourse::TargetState& tgt,
        const plane::model::VehicleState& ego, const TargetEstimate& raw_tgt,
        const midcourse::planner::Guidance::Output& gui,
        const midcourse::planner::Guidance::Diagnostics& diag, double dt_act,
        bool new_measurement) {
        if (snapshot_accum_s_ < 1.0) return;

        const bool velocity_mode = cfg_.control_output_mode ==
            plane::algorithm::MidcourseControlMode::VelocityAcceleration;
        const double thrust_raw = gui.attitude_cmd.thrust;
        const double thrust_norm =
            std::clamp(thrust_raw / kThrustNormalizeN, 0.0, 1.0);
        const bool thrust_clamped =
            std::abs(thrust_norm * kThrustNormalizeN - thrust_raw) > 1e-6;

        mlog::Snapshot s;
        s.cfg_ok = configured_;
        s.tgt_ok = tgt.valid;
        s.upd_ok = true;
        s.call_no = call_no_;
        s.dt_cfg = cfg_.update_dt_s;
        s.dt_act = dt_act;
        s.dt_min = dt_min_;
        s.dt_max = dt_max_;
        s.dt_miss = dt_miss_;

        s.phase = diag.phase;
        s.has_traj = diag.has_traj;
        s.following = gui.following;
        s.recovering = gui.recovering;
        s.terminal_latched = diag.terminal_latched;
        s.hold_s = diag.hold_s;
        s.recovery_hold_s = diag.recovery_hold_s;

        s.tgt_valid = tgt.valid;
        s.tgt_new = new_measurement;
        s.tgt_sigma_known = false;  // 契约无 sigma，经 facade 恒为 0
        s.tgt_age_s = tgt.age_s;
        s.tgt_sigma_pos = tgt.sigma_pos;
        s.tgt_sigma_vel = tgt.sigma_vel;
        s.tgt_ts = raw_tgt.timestamp_ms;

        s.ego_pos = cur.pos;
        s.ego_vel = cur.vel;
        s.tgt_pos = tgt.pos;
        s.tgt_vel = tgt.vel;
        s.ego_alt = ego.geoPos.altitude;
        s.ego_height = ego.geoPos.height;
        s.tgt_alt = raw_tgt.geo.altitude;
        s.tgt_height = raw_tgt.geo.height;
        s.start_alt = ego.startPos.altitude;
        s.start_height = ego.startPos.height;

        s.hp_feasible = gui.handover_point.feasible;
        s.hp_pos = gui.handover_point.pos;
        s.hp_t_h = gui.handover_point.t_h;
        s.eta_s = gui.eta_seconds;
        s.plan_sigma = diag.plan_sigma;
        s.replan_count = diag.replan_count;
        s.plan_attempts = diag.plan_attempts;
        s.replan_fail_streak = diag.replan_fail_streak;
        s.replan_reason = diag.last_replan_reason;

        s.mode = static_cast<int>(cfg_.control_output_mode);
        s.velocity_mode = velocity_mode;
        s.thrust_raw = velocity_mode ? 0.0 : thrust_raw;
        s.thrust_norm = velocity_mode ? 0.0 : thrust_norm;
        s.thrust_clamped = velocity_mode ? false : thrust_clamped;
        s.q = gui.attitude_cmd.q;
        s.v_cmd = gui.ref_vel;
        s.a_cmd = gui.ref_accel;
        s.off_boresight_deg = gui.off_boresight_deg;
        s.body_rate_deg_s = gui.body_rate_deg_s;

        mlog::snapshot(s);

        snapshot_accum_s_ = 0.0;
        dt_min_ = 0.0;
        dt_max_ = 0.0;
        dt_count_ = 0;
        dt_miss_ = 0;
    }

    std::unique_ptr<midcourse::planner::Guidance> guidance_;  // setConfig 后建立
    MidCourseConfig cfg_;  // 保留以复用 update_dt_s 等
    bool configured_ = false;
    bool has_last_t_ = false;     // 是否已收到过量测（新量测判定）
    std::int64_t last_t_ms_ = 0;  // 最近真实量测时间戳
    double target_age_s_ = 0.0;   // 相同时间戳复用时按 dt 累加

    // 调用节律与快照限频
    std::chrono::steady_clock::time_point last_call_tp_{};
    bool has_last_call_tp_ = false;
    double snapshot_accum_s_ = 0.0;
    double dt_min_ = 0.0;
    double dt_max_ = 0.0;
    int dt_count_ = 0;
    int dt_miss_ = 0;
    long long call_no_ = 0;

    // 错误限频：同码最多 1 Hz，保留累计次数
    std::string last_err_code_;
    std::chrono::steady_clock::time_point last_err_log_tp_{};
    int err_count_ = 0;
};

MidcoursePlanner::MidcoursePlanner() : impl_(std::make_unique<Impl>()) {}
MidcoursePlanner::~MidcoursePlanner() = default;
MidcoursePlanner::MidcoursePlanner(MidcoursePlanner&&) noexcept = default;
MidcoursePlanner& MidcoursePlanner::operator=(
    MidcoursePlanner&&) noexcept = default;

bool MidcoursePlanner::setConfig(const MidCourseConfig& config,
                                 std::string& error) {
    return impl_->setConfig(config, error);
}

bool MidcoursePlanner::update(const plane::model::VehicleState& ego,
                              const TargetEstimate& target,
                              MidCourseOutput& out, std::string& error) {
    return impl_->update(ego, target, out, error);
}

bool MidcoursePlanner::notifyHandoverConfirmed(std::string& error) {
    return impl_->notifyHandoverConfirmed(error);
}

}  // namespace plane::algorithm
