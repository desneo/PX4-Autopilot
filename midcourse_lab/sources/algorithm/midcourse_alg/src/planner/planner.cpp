// 五次多项式轨迹规划实现。
//
// plan：三轴闭式解 + [0, T] 全程采样校验；T 由外层给定，本层不搜索。
// eval：按升幂系数求位置/速度/加速度，越界按多项式自然外推。
#include "midcourse/planner/planner.h"

#include <algorithm>
#include <cmath>


namespace midcourse::planner {
namespace {

constexpr double kLimitTol = 1e-9;   // 限值比较的数值容差
constexpr double kSampleDt = 0.02;   // 全程采样步长 s

struct Pva {
    double p = 0.0;
    double v = 0.0;
    double a = 0.0;
};

// 单轴求值：p = Σ ci t^i，v、a 为其一、二阶导（升幂系数）
Pva evalAxis(const std::array<double, 6>& c, double t) {
    Pva r;
    r.p = c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5]))));
    r.v = c[1] + t * (2.0 * c[2] + t * (3.0 * c[3] + t * (4.0 * c[4] + t * 5.0 * c[5])));
    r.a = 2.0 * c[2] + t * (6.0 * c[3] + t * (12.0 * c[4] + t * 20.0 * c[5]));
    return r;
}

// 单轴五次多项式闭式解：两端位置/速度/加速度共 6 个条件
std::array<double, 6> solveQuintic(double p0, double v0, double a0,
                                   double p1, double v1, double a1, double T) {
    const double h = p1 - p0;
    const double T2 = T * T;
    const double T3 = T2 * T;
    const double T4 = T3 * T;
    const double T5 = T4 * T;
    std::array<double, 6> c{};
    c[0] = p0;
    c[1] = v0;
    c[2] = 0.5 * a0;
    c[3] = (20.0 * h - (8.0 * v1 + 12.0 * v0) * T - (3.0 * a0 - a1) * T2) / (2.0 * T3);
    c[4] = (-30.0 * h + (14.0 * v1 + 16.0 * v0) * T + (3.0 * a0 - 2.0 * a1) * T2) /
           (2.0 * T4);
    c[5] = (12.0 * h - 6.0 * (v1 + v0) * T - (a0 - a1) * T2) / (2.0 * T5);
    return c;
}

}  // namespace

PlanState Trajectory::state_at(double t) const {
    if (segments_.empty()) return {};
    double local_t = t;
    const Segment* active = &segments_.back();
    for (const auto& segment : segments_) {
        if (local_t <= segment.duration) {
            active = &segment;
            break;
        }
        local_t -= segment.duration;
    }
    // 超出末段时按末段多项式自然外推，与单段轨迹原行为一致。
    const double tau = active->time_offset + local_t;
    const Pva x = evalAxis(active->cx, tau);
    const Pva y = evalAxis(active->cy, tau);
    const Pva z = evalAxis(active->cz, tau);
    PlanState s;
    s.pos = {x.p, y.p, z.p};
    s.vel = {x.v, y.v, z.v};
    s.accel = {x.a, y.a, z.a};
    return s;
}

Trajectory Trajectory::stitch(const Trajectory& prefix, double prefix_start,
                              double prefix_duration, const Trajectory& suffix) {
    Trajectory out;
    if (prefix.segments_.empty() || suffix.segments_.empty() ||
        prefix_start < 0.0 || prefix_duration <= 0.0 ||
        prefix_start + prefix_duration > prefix.T_ + 1e-9 ||
        !prefix.feasible_ || !suffix.feasible_) {
        return out;
    }

    const double prefix_end = prefix_start + prefix_duration;
    double segment_start = 0.0;
    for (const auto& segment : prefix.segments_) {
        const double segment_end = segment_start + segment.duration;
        const double keep_begin = std::max(prefix_start, segment_start);
        const double keep_end = std::min(prefix_end, segment_end);
        if (keep_end > keep_begin) {
            Segment kept = segment;
            kept.time_offset += keep_begin - segment_start;
            kept.duration = keep_end - keep_begin;
            out.segments_.push_back(kept);
        }
        segment_start = segment_end;
    }
    out.segments_.insert(out.segments_.end(),
                         suffix.segments_.begin(), suffix.segments_.end());
    out.T_ = prefix_duration + suffix.T_;
    out.feasible_ = true;
    out.violation_ = Violation::None;
    out.violation_t_ = 0.0;
    // 峰值取两段最大：prefix 的峰值为整段记录，保留窗口外的峰值可能
    // 略高估（见头文件注释，方向上偏保守）
    out.v_peak_ = std::max(prefix.v_peak_, suffix.v_peak_);
    out.a_peak_ = std::max(prefix.a_peak_, suffix.a_peak_);
    return out;
}

Planner::Planner(Config cfg) : cfg_(cfg), resolver_(cfg_.vehicle) {}

Trajectory Planner::plan(const PlanState& s0, const PlanState& s1,
                         double T) const {
    Trajectory traj;
    traj.T_ = T;

    // 时长不可行：不解系数，直接返回（避免 T ≤ 0 除零）
    if (T <= 0.0) {
        traj.feasible_ = false;
        traj.violation_ = Violation::Duration;
        traj.violation_t_ = 0.0;
        return traj;
    }

    Trajectory::Segment segment;
    segment.cx = solveQuintic(s0.pos[0], s0.vel[0], s0.accel[0],
                              s1.pos[0], s1.vel[0], s1.accel[0], T);
    segment.cy = solveQuintic(s0.pos[1], s0.vel[1], s0.accel[1],
                              s1.pos[1], s1.vel[1], s1.accel[1], T);
    segment.cz = solveQuintic(s0.pos[2], s0.vel[2], s0.accel[2],
                              s1.pos[2], s1.vel[2], s1.accel[2], T);
    segment.duration = T;
    traj.segments_.push_back(segment);

    // 全程采样校验。范数约束下的极值需解五/八次方程，无闭式解，
    // 采样是唯一可行做法；0.02 s 步长的漏检量级在 1e-4，远小于真实余量。
    traj.feasible_ = true;
    traj.violation_ = Violation::None;
    traj.violation_t_ = 0.0;

    const int n = std::max(2, static_cast<int>(std::ceil(T / kSampleDt)));
    double v_peak = 0.0, a_peak = 0.0;
    for (int k = 0; k <= n; ++k) {
        const double t = T * static_cast<double>(k) / static_cast<double>(n);
        const PlanState s = traj.state_at(t);

        const double vh = std::sqrt(s.vel[0] * s.vel[0] + s.vel[1] * s.vel[1]);
        const double vz = s.vel[2];
        const double acc =
            std::sqrt(s.accel[0] * s.accel[0] + s.accel[1] * s.accel[1] +
                      s.accel[2] * s.accel[2]);
        // 峰值顺带记录（评价函数用），|v| 取三维范数与原 peakVals
        // 采样口径一致；不可行轨迹的峰值无意义，保持 0。
        v_peak = std::max(v_peak, std::sqrt(vh * vh + vz * vz));
        a_peak = std::max(a_peak, acc);

        Violation v = Violation::None;
        if (vh > cfg_.vehicle.max_speed + kLimitTol) {
            v = Violation::Speed;
        } else if (-s.vel[2] > cfg_.vehicle.max_climb + kLimitTol) {
            v = Violation::Climb;  // NED 下 vz < 0 为爬升
        } else if (s.vel[2] > cfg_.vehicle.max_descent + kLimitTol) {
            v = Violation::Descent;
        } else if (acc > cfg_.vehicle.max_accel + kLimitTol) {
            v = Violation::Accel;
        } else if (resolver_.solveThrust(s.vel, s.accel).clipped()) {
            v = Violation::Attitude;  // 推力或倾角饱和
        } else if (cfg_.min_altitude_m > 0.0 &&
                   s.pos[2] > -cfg_.min_altitude_m + kLimitTol) {
            v = Violation::Altitude;  // 航迹高度 = −z，低于最低离地高度
        }

        if (v != Violation::None) {
            traj.feasible_ = false;
            traj.violation_ = v;
            traj.violation_t_ = t;
            break;
        }
    }
    // 峰值仅在可行轨迹上有意义（违例轨迹的 cost 不参与比较）
    if (traj.feasible_) {
        traj.v_peak_ = v_peak;
        traj.a_peak_ = a_peak;
    }
    return traj;
}

}  // namespace midcourse::planner
