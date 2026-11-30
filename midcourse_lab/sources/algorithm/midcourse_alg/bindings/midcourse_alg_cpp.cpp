// midcourse_alg_cpp pybind11 绑定层：把中制导算法库暴露给 Python。
//
// Python 侧不直接使用本模块——interceptor_sim 将来经自己的桥接层
// 按路径加载（模式同 interceptor_sim/cpp_kernel.py 加载 onboard_cpp）。
// 骨架阶段：IMM 为完整实现（复制自 midcourse），其余类为桩——
// 绑定已按最终接口写好，实现填充后无需改绑定。
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "midcourse/estimator/estimator.h"
#include "midcourse/planner/guidance.h"

namespace py = pybind11;

PYBIND11_MODULE(midcourse_alg_cpp, m) {
    m.doc() = "midcourse_alg 中制导算法库绑定（IMM / Basket / Planner"
              " / AttitudeResolver / Corrector / Guidance）";

    // ---------- 公共类型 ----------
    py::class_<midcourse::TargetState>(m, "TargetState")
        .def(py::init<>())
        .def_readwrite("pos", &midcourse::TargetState::pos)
        .def_readwrite("vel", &midcourse::TargetState::vel)
        .def_readwrite("accel", &midcourse::TargetState::accel)
        .def_readwrite("sigma_pos", &midcourse::TargetState::sigma_pos)
        .def_readwrite("sigma_vel", &midcourse::TargetState::sigma_vel)
        .def_readwrite("valid", &midcourse::TargetState::valid)
        .def_readwrite("age_s", &midcourse::TargetState::age_s);

    py::class_<midcourse::PlanState>(m, "PlanState")
        .def(py::init<>())
        .def_readwrite("pos", &midcourse::PlanState::pos)
        .def_readwrite("vel", &midcourse::PlanState::vel)
        .def_readwrite("accel", &midcourse::PlanState::accel);

    py::class_<midcourse::Quat>(m, "Quat")
        .def(py::init<>())
        .def_readwrite("w", &midcourse::Quat::w)
        .def_readwrite("x", &midcourse::Quat::x)
        .def_readwrite("y", &midcourse::Quat::y)
        .def_readwrite("z", &midcourse::Quat::z);

    // ---------- IMM（复制自 midcourse，完整实现） ----------
    py::class_<midcourse::estimator::TimedMeas>(m, "TimedMeas")
        .def(py::init<>())
        .def(py::init<double, midcourse::Vec3i>(), py::arg("t_ms"),
             py::arg("pos"))
        .def_readwrite("t_ms", &midcourse::estimator::TimedMeas::t_ms)
        .def_readwrite("pos", &midcourse::estimator::TimedMeas::pos);

    py::class_<midcourse::estimator::ImmModelSpec>(m, "ImmModelSpec")
        .def(py::init<>())
        .def_readwrite("name", &midcourse::estimator::ImmModelSpec::name)
        .def_readwrite("dyn", &midcourse::estimator::ImmModelSpec::dyn)
        .def_readwrite("q", &midcourse::estimator::ImmModelSpec::q);

    py::enum_<midcourse::estimator::DynModel>(m, "DynModel")
        .value("CV", midcourse::estimator::DynModel::CV)
        .value("CA", midcourse::estimator::DynModel::CA);

    py::class_<midcourse::estimator::IMMFilter::Config>(m, "ImmConfig")
        .def(py::init<>())
        .def_readwrite("dt", &midcourse::estimator::IMMFilter::Config::dt)
        .def_readwrite("meas_sigma", &midcourse::estimator::IMMFilter::Config::meas_sigma)
        .def_readwrite("models", &midcourse::estimator::IMMFilter::Config::models)
        .def_readwrite("trans_prob", &midcourse::estimator::IMMFilter::Config::trans_prob)
        .def_readwrite("fuse_prob_floor", &midcourse::estimator::IMMFilter::Config::fuse_prob_floor);

    py::class_<midcourse::estimator::IMMFilter>(m, "IMMFilter")
        .def(py::init<const midcourse::estimator::IMMFilter::Config&>())
        .def("set_dt", &midcourse::estimator::IMMFilter::set_dt)
        .def("initialize",
             py::overload_cast<const midcourse::Vec3i&, double, double>(
                 &midcourse::estimator::IMMFilter::initialize),
             py::arg("z0"), py::arg("pos_sigma") = 100.0,
             py::arg("vel_sigma") = 100.0)
        .def("initializeHistory", &midcourse::estimator::IMMFilter::initializeHistory,
             py::arg("hist"), py::arg("pos_sigma") = 100.0,
             py::arg("vel_sigma") = 100.0, py::arg("accel_sigma") = 50.0)
        .def("step", &midcourse::estimator::IMMFilter::step)
        .def("pos", &midcourse::estimator::IMMFilter::pos)
        .def("vel", &midcourse::estimator::IMMFilter::vel)
        .def("accel", &midcourse::estimator::IMMFilter::accel)
        .def("mode_probs", &midcourse::estimator::IMMFilter::mode_probs)
        .def("fused_cov", &midcourse::estimator::IMMFilter::fused_cov)
        .def("dominant_model", &midcourse::estimator::IMMFilter::dominant_model);

    // ---------- 目标估计器组件（包 IMMFilter） ----------
    py::class_<midcourse::estimator::TargetEstimator>(m, "TargetEstimator")
        .def(py::init<midcourse::estimator::IMMFilter::Config>())
        .def("init", &midcourse::estimator::TargetEstimator::init)
        .def("update", &midcourse::estimator::TargetEstimator::update)
        .def("initialized", &midcourse::estimator::TargetEstimator::initialized);

    // ---------- 共享车体模型（姿态反解与交班区共用） ----------
    py::class_<midcourse::planner::VehicleConfig>(m, "VehicleConfig")
        .def(py::init<>())
        .def_readwrite("mass", &midcourse::planner::VehicleConfig::mass)
        .def_readwrite("g0", &midcourse::planner::VehicleConfig::g0)
        .def_readwrite("drag_k", &midcourse::planner::VehicleConfig::drag_k)
        .def_readwrite("max_thrust", &midcourse::planner::VehicleConfig::max_thrust)
        .def_readwrite("max_tilt_deg", &midcourse::planner::VehicleConfig::max_tilt_deg)
        .def_readwrite("max_speed", &midcourse::planner::VehicleConfig::max_speed)
        .def_readwrite("max_climb", &midcourse::planner::VehicleConfig::max_climb)
        .def_readwrite("max_descent", &midcourse::planner::VehicleConfig::max_descent)
        .def_readwrite("max_accel", &midcourse::planner::VehicleConfig::max_accel);

    // ---------- 交班区 ----------
    py::class_<midcourse::planner::BasketConfig>(m, "BasketConfig")
        .def(py::init<>())
        .def_readwrite("half_fov_deg", &midcourse::planner::BasketConfig::half_fov_deg)
        .def_readwrite("r_capture_min", &midcourse::planner::BasketConfig::r_capture_min)
        .def_readwrite("r_capture_max", &midcourse::planner::BasketConfig::r_capture_max)
        .def_readwrite("r_capture_nominal",
                       &midcourse::planner::BasketConfig::r_capture_nominal)
        .def_readwrite("capture_discount",
                       &midcourse::planner::BasketConfig::capture_discount)
        .def_readwrite("sigma_dot_max_deg_s",
                       &midcourse::planner::BasketConfig::sigma_dot_max_deg_s)
        .def_readwrite("speed_ratio", &midcourse::planner::BasketConfig::speed_ratio)
        .def_readwrite("min_altitude_m",
                       &midcourse::planner::BasketConfig::min_altitude_m)
        .def_readwrite("vehicle", &midcourse::planner::BasketConfig::vehicle)
        .def_readwrite("tol_pos_m", &midcourse::planner::BasketConfig::tol_pos_m)
        .def_readwrite("tol_vel_m", &midcourse::planner::BasketConfig::tol_vel_m)
        .def_readwrite("tol_accel_m_s2",
                       &midcourse::planner::BasketConfig::tol_accel_m_s2)
        .def_readwrite("tol_angle_deg", &midcourse::planner::BasketConfig::tol_angle_deg)
        .def_readwrite("replan_shift_ratio",
                       &midcourse::planner::BasketConfig::replan_shift_ratio)
        .def_readwrite("replan_shift_min_m",
                       &midcourse::planner::BasketConfig::replan_shift_min_m);

    py::class_<midcourse::planner::HandoverPoint>(m, "HandoverPoint")
        .def(py::init<>())
        .def_readwrite("pos", &midcourse::planner::HandoverPoint::pos)
        .def_readwrite("vel", &midcourse::planner::HandoverPoint::vel)
        .def_readwrite("accel", &midcourse::planner::HandoverPoint::accel)
        .def_readwrite("feasible", &midcourse::planner::HandoverPoint::feasible)
        .def_readwrite("t_h", &midcourse::planner::HandoverPoint::t_h);

    py::enum_<midcourse::planner::HandoverReject>(m, "HandoverReject")
        .value("OK", midcourse::planner::HandoverReject::None)
        .value("NoTarget", midcourse::planner::HandoverReject::NoTarget)
        .value("Tilt", midcourse::planner::HandoverReject::Tilt)
        .value("Thrust", midcourse::planner::HandoverReject::Thrust)
        .value("Speed", midcourse::planner::HandoverReject::Speed)
        .value("Accel", midcourse::planner::HandoverReject::Accel)
        .value("LosRate", midcourse::planner::HandoverReject::LosRate)
        .value("Geometry", midcourse::planner::HandoverReject::Geometry);

    py::class_<midcourse::planner::HandoverDiagnostics>(m, "HandoverDiagnostics")
        .def(py::init<>())
        .def_readwrite("axis", &midcourse::planner::HandoverDiagnostics::axis)
        .def_readwrite("range_m", &midcourse::planner::HandoverDiagnostics::range_m)
        .def_readwrite("los_elevation_deg",
                       &midcourse::planner::HandoverDiagnostics::los_elevation_deg)
        .def_readwrite("closing_speed_mps",
                       &midcourse::planner::HandoverDiagnostics::closing_speed_mps)
        .def_readwrite("sigma_dot_deg_s",
                       &midcourse::planner::HandoverDiagnostics::sigma_dot_deg_s)
        .def_readwrite("tilt_deg", &midcourse::planner::HandoverDiagnostics::tilt_deg)
        .def_readwrite("thrust_n", &midcourse::planner::HandoverDiagnostics::thrust_n)
        .def_readwrite("tilt_margin_deg",
                       &midcourse::planner::HandoverDiagnostics::tilt_margin_deg)
        .def_readwrite("accel_margin", &midcourse::planner::HandoverDiagnostics::accel_margin)
        .def_readwrite("speed_margin", &midcourse::planner::HandoverDiagnostics::speed_margin)
        .def_readwrite("fov_margin_deg",
                       &midcourse::planner::HandoverDiagnostics::fov_margin_deg)
        .def_readwrite("reason", &midcourse::planner::HandoverDiagnostics::reason)
        .def_readwrite("candidate_index",
                       &midcourse::planner::HandoverDiagnostics::candidate_index);

    py::class_<midcourse::planner::Basket>(m, "Basket")
        .def(py::init<midcourse::planner::BasketConfig>())
        .def("compute",
             py::overload_cast<const midcourse::TargetState&, double>(
                 &midcourse::planner::Basket::compute, py::const_))
        .def("compute_with_diag",
             [](const midcourse::planner::Basket& b,
                const midcourse::TargetState& tgt, double t_h) {
                 midcourse::planner::HandoverDiagnostics diag;
                 auto hp = b.compute(tgt, t_h, &diag);
                 return py::make_tuple(hp, diag);
             },
             py::arg("tgt"), py::arg("t_h"))
        .def("contains", &midcourse::planner::Basket::contains)
        .def("needReplan", &midcourse::planner::Basket::needReplan);

    // ---------- 轨迹规划 ----------
    py::class_<midcourse::planner::Planner::Config>(m, "PlannerConfig")
        .def(py::init<>())
        .def_readwrite("vehicle", &midcourse::planner::Planner::Config::vehicle)
        .def_readwrite("min_altitude_m",
                       &midcourse::planner::Planner::Config::min_altitude_m);

    py::enum_<midcourse::planner::Violation>(m, "Violation")
        .value("None", midcourse::planner::Violation::None)
        .value("Speed", midcourse::planner::Violation::Speed)
        .value("Climb", midcourse::planner::Violation::Climb)
        .value("Descent", midcourse::planner::Violation::Descent)
        .value("Accel", midcourse::planner::Violation::Accel)
        .value("Attitude", midcourse::planner::Violation::Attitude)
        .value("Altitude", midcourse::planner::Violation::Altitude)
        .value("Duration", midcourse::planner::Violation::Duration);

    py::class_<midcourse::planner::Trajectory>(m, "Trajectory")
        .def_static("stitch", &midcourse::planner::Trajectory::stitch,
                    py::arg("prefix"), py::arg("prefix_start"),
                    py::arg("prefix_duration"), py::arg("suffix"))
        .def("state_at", &midcourse::planner::Trajectory::state_at)
        .def("duration", &midcourse::planner::Trajectory::duration)
        .def("feasible", &midcourse::planner::Trajectory::feasible)
        .def("violation_time", &midcourse::planner::Trajectory::violation_time)
        .def("violation", &midcourse::planner::Trajectory::violation);

    py::class_<midcourse::planner::Planner>(m, "Planner")
        .def(py::init<midcourse::planner::Planner::Config>())
        .def("plan", &midcourse::planner::Planner::plan);

    // ---------- 姿态反解 + LOS 修正 ----------
    py::class_<midcourse::planner::AttitudeCmd>(m, "AttitudeCmd")
        .def(py::init<>())
        .def_readwrite("q", &midcourse::planner::AttitudeCmd::q)
        .def_readwrite("thrust", &midcourse::planner::AttitudeCmd::thrust);

    py::class_<midcourse::planner::AttitudeResolver>(m, "AttitudeResolver")
        .def(py::init<midcourse::planner::VehicleConfig>())
        .def("resolve", &midcourse::planner::AttitudeResolver::resolve);

    py::class_<midcourse::planner::Corrector::Config>(m, "CorrectorConfig")
        .def(py::init<>())
        .def_readwrite("gain", &midcourse::planner::Corrector::Config::gain)
        .def_readwrite("convergence_k",
                       &midcourse::planner::Corrector::Config::convergence_k);

    py::class_<midcourse::planner::Corrector>(m, "Corrector")
        .def(py::init<midcourse::planner::Corrector::Config>())
        .def("offset", &midcourse::planner::Corrector::offset);

    // ---------- 顶层中制导律 ----------
    py::class_<midcourse::planner::SearchResult>(m, "SearchResult")
        .def(py::init<>())
        .def_readwrite("feasible", &midcourse::planner::SearchResult::feasible)
        .def_readwrite("traj", &midcourse::planner::SearchResult::traj)
        .def_readwrite("hp", &midcourse::planner::SearchResult::hp)
        .def_readwrite("t_h", &midcourse::planner::SearchResult::t_h);

    py::class_<midcourse::planner::CostWeights>(m, "CostWeights")
        .def(py::init<>())
        .def_readwrite("w_time", &midcourse::planner::CostWeights::w_time)
        .def_readwrite("w_speed", &midcourse::planner::CostWeights::w_speed)
        .def_readwrite("w_accel", &midcourse::planner::CostWeights::w_accel);

    py::class_<midcourse::planner::Guidance::Measurements>(m, "Measurements")
        .def(py::init<>())
        .def_readwrite("los_meas", &midcourse::planner::Guidance::Measurements::los_meas)
        .def_readwrite("has_los", &midcourse::planner::Guidance::Measurements::has_los);

    py::class_<midcourse::planner::Guidance::Output>(m, "Output")
        .def(py::init<>())
        .def_readwrite("attitude_cmd", &midcourse::planner::Guidance::Output::attitude_cmd)
        .def_readwrite("eta_seconds", &midcourse::planner::Guidance::Output::eta_seconds)
        .def_readwrite("terminal_confirmed",
                       &midcourse::planner::Guidance::Output::terminal_confirmed)
        .def_readwrite("following", &midcourse::planner::Guidance::Output::following)
        .def_readwrite("recovering", &midcourse::planner::Guidance::Output::recovering)
        .def_readwrite("handover_point",
                       &midcourse::planner::Guidance::Output::handover_point)
        .def_readwrite("ref_vel", &midcourse::planner::Guidance::Output::ref_vel)
        .def_readwrite("ref_accel", &midcourse::planner::Guidance::Output::ref_accel)
        .def_readwrite("off_boresight_deg",
                       &midcourse::planner::Guidance::Output::off_boresight_deg)
        .def_readwrite("body_rate_deg_s",
                       &midcourse::planner::Guidance::Output::body_rate_deg_s);

    py::class_<midcourse::planner::Guidance::Config>(m, "GuidanceConfig")
        .def(py::init<>())
        .def_readwrite("basket", &midcourse::planner::Guidance::Config::basket)
        .def_readwrite("planner", &midcourse::planner::Guidance::Config::planner)
        .def_readwrite("vehicle", &midcourse::planner::Guidance::Config::vehicle)
        .def_readwrite("corrector", &midcourse::planner::Guidance::Config::corrector)
        .def_readwrite("t_scan_step",
                       &midcourse::planner::Guidance::Config::t_scan_step)
        .def_readwrite("t_hi_ratio",
                       &midcourse::planner::Guidance::Config::t_hi_ratio)
        .def_readwrite("target_invalid_grace_s",
                       &midcourse::planner::Guidance::Config::target_invalid_grace_s)
        .def_readwrite("track_gain_k",
                       &midcourse::planner::Guidance::Config::track_gain_k)
        .def_readwrite("track_max_corr",
                       &midcourse::planner::Guidance::Config::track_max_corr)
        .def_readwrite("recovery_gain_k",
                       &midcourse::planner::Guidance::Config::recovery_gain_k)
        .def_readwrite("recovery_margin_m",
                       &midcourse::planner::Guidance::Config::recovery_margin_m)
        .def_readwrite("recovery_exit_hold_s",
                       &midcourse::planner::Guidance::Config::recovery_exit_hold_s)
        .def_readwrite("follow_gain_k",
                       &midcourse::planner::Guidance::Config::follow_gain_k)
        .def_readwrite("follow_filter_a",
                       &midcourse::planner::Guidance::Config::follow_filter_a)
        .def_readwrite("follow_vel_tau_s",
                       &midcourse::planner::Guidance::Config::follow_vel_tau_s)
        .def_readwrite("confirm_boresight_deg",
                       &midcourse::planner::Guidance::Config::confirm_boresight_deg)
        .def_readwrite("confirm_rate_deg_s",
                       &midcourse::planner::Guidance::Config::confirm_rate_deg_s)
        .def_readwrite("confirm_hold_s",
                       &midcourse::planner::Guidance::Config::confirm_hold_s)
        .def_readwrite("enable_internal_terminal_confirmation",
                       &midcourse::planner::Guidance::Config::enable_internal_terminal_confirmation)
        .def_readwrite("replan_stitch_s",
                       &midcourse::planner::Guidance::Config::replan_stitch_s)
        .def_readwrite("replan_max_interval",
                       &midcourse::planner::Guidance::Config::replan_max_interval)
        .def_readwrite("replan_improve_ratio",
                       &midcourse::planner::Guidance::Config::replan_improve_ratio)
        .def_readwrite("use_cost_search",
                       &midcourse::planner::Guidance::Config::use_cost_search)
        .def_readwrite("cost", &midcourse::planner::Guidance::Config::cost);

    py::class_<midcourse::planner::Guidance>(m, "Guidance")
        .def(py::init<midcourse::planner::Guidance::Config>())
        .def("update", &midcourse::planner::Guidance::update)
        .def("notify_handover_confirmed",
             &midcourse::planner::Guidance::notifyHandoverConfirmed)
        .def("search_first_feasible",
             &midcourse::planner::Guidance::searchFirstFeasible)
        .def("search_best_cost",
             &midcourse::planner::Guidance::searchBestByCost)
        .def("has_traj", &midcourse::planner::Guidance::hasTraj)
        .def("current_traj", &midcourse::planner::Guidance::currentTraj)
        .def("replan_count", &midcourse::planner::Guidance::replanCount);
}
