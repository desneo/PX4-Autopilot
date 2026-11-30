#include "mc_log.h"

#include <cstdio>
#include <string>
#include <vector>

#include "midcourse/diag_log.h"

namespace midcourse::facade::log {
namespace {

namespace dlog = midcourse::diag;

std::string vec3(const midcourse::Vec3& v, int precision) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%.*f,%.*f,%.*f", precision, v[0],
                  precision, v[1], precision, v[2]);
    return buf;
}

std::string quat(const midcourse::Quat& q) {
    char buf[128];
    std::snprintf(buf, sizeof(buf), "%.3f,%.3f,%.3f,%.3f", q.w, q.x, q.y,
                  q.z);
    return buf;
}

void addError(std::vector<dlog::Field>& fields, const std::string& error) {
    if (!error.empty()) fields.push_back(dlog::f("err", error));
}

}  // namespace

void config(const plane::algorithm::MidCourseConfig& cfg, bool ok,
            const std::string& error) {
    std::vector<dlog::Field> fields;
    fields.reserve(48);
    fields.push_back(dlog::f("ok", ok));
    addError(fields, error);
    fields.push_back(dlog::f("dt", cfg.update_dt_s));
    fields.push_back(dlog::f("v_max", cfg.max_horizontal_speed_m_s));
    fields.push_back(dlog::f("climb", cfg.max_climb_speed_m_s));
    fields.push_back(dlog::f("descent", cfg.max_descent_speed_m_s));
    fields.push_back(dlog::f("accel", cfg.cmd_accel_max_m_s2));
    fields.push_back(dlog::f("v_des", cfg.v_desired_m_s));
    fields.push_back(dlog::f("tau_ff", cfg.tau_ff_s));
    fields.push_back(dlog::f("r_min", cfg.r_min_m));
    fields.push_back(dlog::f("grace", cfg.target_invalid_grace_s));
    fields.push_back(
        dlog::f("mode", static_cast<int>(cfg.control_output_mode)));
    fields.push_back(
        dlog::f("internal_confirm",
                cfg.enable_internal_terminal_confirmation));
    fields.push_back(dlog::f("fov", cfg.half_fov_deg));
    fields.push_back(dlog::f("rc_min", cfg.r_capture_min_m));
    fields.push_back(dlog::f("rc_max", cfg.r_capture_max_m));
    fields.push_back(dlog::f("rc_nom", cfg.r_capture_nominal_m));
    fields.push_back(dlog::f("rc_disc", cfg.capture_discount));
    fields.push_back(dlog::f("sigma_dot", cfg.sigma_dot_max_deg_s));
    fields.push_back(dlog::f("speed_ratio", cfg.speed_ratio));
    fields.push_back(dlog::f("tol_p", cfg.tol_pos_m));
    fields.push_back(dlog::f("tol_v", cfg.tol_vel_m));
    fields.push_back(dlog::f("tol_a", cfg.tol_accel_m_s2));
    fields.push_back(dlog::f("min_alt", cfg.min_altitude_m));
    fields.push_back(dlog::f("scan", cfg.t_scan_step));
    fields.push_back(dlog::f("cost_search", cfg.use_cost_search));
    fields.push_back(dlog::f("w_time", cfg.w_time));
    fields.push_back(dlog::f("w_speed", cfg.w_speed));
    fields.push_back(dlog::f("w_accel", cfg.w_accel));
    fields.push_back(dlog::f("replan_min", cfg.replan_min_interval));
    fields.push_back(dlog::f("replan_max", cfg.replan_max_interval));
    fields.push_back(dlog::f("stitch", cfg.replan_stitch_s));
    fields.push_back(dlog::f("improve", cfg.replan_improve_ratio));
    fields.push_back(dlog::f("shift_ratio", cfg.replan_shift_ratio));
    fields.push_back(dlog::f("shift_min", cfg.replan_shift_min_m));
    fields.push_back(dlog::f("track_k", cfg.track_gain_k));
    fields.push_back(dlog::f("track_corr", cfg.track_max_corr));
    fields.push_back(dlog::f("rec_k", cfg.recovery_gain_k));
    fields.push_back(dlog::f("rec_margin", cfg.recovery_margin_m));
    fields.push_back(dlog::f("rec_hold", cfg.recovery_exit_hold_s));
    fields.push_back(dlog::f("follow_k", cfg.follow_gain_k));
    fields.push_back(dlog::f("follow_a", cfg.follow_filter_a));
    fields.push_back(dlog::f("follow_tau", cfg.follow_vel_tau_s));
    fields.push_back(dlog::f("confirm_ob", cfg.confirm_boresight_deg));
    fields.push_back(dlog::f("confirm_rate", cfg.confirm_rate_deg_s));
    fields.push_back(dlog::f("confirm_hold", cfg.confirm_hold_s));
    dlog::event("mc", "CFG", ok ? dlog::Level::Info : dlog::Level::Error,
                fields);
}

void estimatorInit(bool ok, std::size_t history_n, double dt,
                   const std::string& error) {
    std::vector<dlog::Field> fields;
    fields.push_back(dlog::f("ok", ok));
    fields.push_back(dlog::f("hist", static_cast<long long>(history_n)));
    fields.push_back(dlog::f("dt", dt));
    addError(fields, error);
    dlog::event("est", "EST", ok ? dlog::Level::Info : dlog::Level::Error,
                fields);
}

void estimatorUpdate(bool ok, bool first, const std::string& error) {
    if (ok && !first) return;
    std::vector<dlog::Field> fields;
    fields.push_back(dlog::f("ok", ok));
    fields.push_back(dlog::f("kind", "UPD"));
    if (ok) fields.push_back(dlog::f("first", first));
    addError(fields, error);
    dlog::event("est", "EST", ok ? dlog::Level::Info : dlog::Level::Error,
                fields);
}

void plannerError(const char* code, const std::string& error, long long n) {
    dlog::event("mc", "ERR", dlog::Level::Error,
                {dlog::f("code", code), dlog::f("n", n),
                 dlog::f("err", error)});
}

void notify(bool ok, const std::string& error) {
    std::vector<dlog::Field> fields;
    fields.push_back(dlog::f("ok", ok));
    addError(fields, error);
    dlog::event("mc", "NOTIFY", ok ? dlog::Level::Info : dlog::Level::Warn,
                fields);
}

void snapshot(const Snapshot& s) {
    if (!dlog::enabled(dlog::Level::Info)) return;

    std::vector<dlog::Field> fields;
    fields.reserve(56);
    fields.push_back(dlog::f("cfg_ok", s.cfg_ok));
    fields.push_back(dlog::f("tgt_ok", s.tgt_ok));
    fields.push_back(dlog::f("upd_ok", s.upd_ok));
    fields.push_back(dlog::f("n", s.call_no));
    fields.push_back(dlog::f("dt_cfg", s.dt_cfg));
    fields.push_back(dlog::f("dt_act", s.dt_act));
    fields.push_back(dlog::f("dt_min", s.dt_min));
    fields.push_back(dlog::f("dt_max", s.dt_max));
    fields.push_back(dlog::f("miss", s.dt_miss));
    fields.push_back(dlog::f("phase", s.phase));
    fields.push_back(dlog::f("has_traj", s.has_traj));
    fields.push_back(dlog::f("follow", s.following));
    fields.push_back(dlog::f("recov", s.recovering));
    fields.push_back(dlog::f("term_latch", s.terminal_latched));
    fields.push_back(dlog::f("hold", s.hold_s));
    fields.push_back(dlog::f("recov_hold", s.recovery_hold_s));
    fields.push_back(dlog::f("tgt_valid", s.tgt_valid));
    fields.push_back(dlog::f("tgt_new", s.tgt_new));
    fields.push_back(dlog::f("age", s.tgt_age_s));
    fields.push_back(dlog::f("tgt_ts", s.tgt_ts));
    fields.push_back(dlog::f("sig_p", s.tgt_sigma_pos));
    fields.push_back(dlog::f("sig_v", s.tgt_sigma_vel));
    fields.push_back(dlog::f("sig_known", s.tgt_sigma_known));
    fields.push_back(dlog::f("hp_ok", s.hp_feasible));
    fields.push_back(dlog::f("hp_t_h", s.hp_t_h));
    fields.push_back(dlog::f("eta", s.eta_s));
    fields.push_back(dlog::f("plan_sigma", s.plan_sigma));
    fields.push_back(dlog::f("replan", s.replan_count));
    fields.push_back(dlog::f("plan_try", s.plan_attempts));
    fields.push_back(dlog::f("fail_streak", s.replan_fail_streak));
    fields.push_back(dlog::f("replan_why", s.replan_reason));
    fields.push_back(dlog::f("mode", s.mode));
    fields.push_back(dlog::f("vmode", s.velocity_mode));
    fields.push_back(dlog::f("thr_raw", s.thrust_raw));
    fields.push_back(dlog::f("thr_norm", s.thrust_norm));
    fields.push_back(dlog::f("clamp", s.thrust_clamped));

    if (dlog::profile() == dlog::Profile::Diag) {
        fields.push_back(dlog::f("ego_ned", vec3(s.ego_pos, 1)));
        fields.push_back(dlog::f("ego_vel", vec3(s.ego_vel, 2)));
        fields.push_back(dlog::f("tgt_ned", vec3(s.tgt_pos, 1)));
        fields.push_back(dlog::f("tgt_vel", vec3(s.tgt_vel, 2)));
        fields.push_back(dlog::f("ego_alt", s.ego_alt));
        fields.push_back(dlog::f("ego_h", s.ego_height));
        fields.push_back(dlog::f("tgt_alt", s.tgt_alt));
        fields.push_back(dlog::f("tgt_h", s.tgt_height));
        fields.push_back(dlog::f("start_alt", s.start_alt));
        fields.push_back(dlog::f("start_h", s.start_height));
        fields.push_back(dlog::f("hp_ned", vec3(s.hp_pos, 1)));
        if (s.velocity_mode) {
            fields.push_back(dlog::f("vcmd", vec3(s.v_cmd, 2)));
            fields.push_back(dlog::f("acmd", vec3(s.a_cmd, 2)));
        } else {
            fields.push_back(dlog::f("q", quat(s.q)));
        }
        fields.push_back(dlog::f("ob", s.off_boresight_deg));
        fields.push_back(dlog::f("rate", s.body_rate_deg_s));
    }

    dlog::event("mc", "SNAP", dlog::Level::Info, fields);
}

}  // namespace midcourse::facade::log
