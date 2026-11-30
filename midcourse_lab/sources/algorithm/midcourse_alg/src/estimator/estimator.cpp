// 目标估计器组件实现：时间戳差分推 dt + IMM 推进 + 输出装配。
#include "midcourse/estimator/estimator.h"

#include <algorithm>

namespace midcourse::estimator {

TargetEstimator::TargetEstimator(IMMFilter::Config cfg)
    : imm_(cfg), default_dt_(cfg.dt) {}

void TargetEstimator::init(const std::vector<TimedMeas>& hist) {
    imm_.initializeHistory(hist);
    // 历史有效帧可能因丢包而不等间隔；其间隔中位数只用于拟合初始化，
    // 后续滤波以构造配置的标称周期起步，正常更新再由时间戳差分修正。
    imm_.set_dt(default_dt_);
    initialized_ = true;
    has_last_t_ = false;
    has_last_meas_t_ = !hist.empty();
    last_meas_t_ms_ = hist.empty() ? 0 :
        static_cast<std::int64_t>(hist.back().t_ms);
}

TargetState TargetEstimator::update(const Vec3& z_ned, bool has_z,
                                    std::int64_t t_ms) {
    if (!initialized_) return {};

    double dt = default_dt_;
    if (has_last_t_) {
        const double d_ms = static_cast<double>(t_ms - last_t_ms_);
        if (d_ms > 0.0) dt = d_ms / 1000.0;
    }
    last_t_ms_ = t_ms;
    has_last_t_ = true;
    if (has_z) {
        last_meas_t_ms_ = t_ms;
        has_last_meas_t_ = true;
    }

    imm_.set_dt(dt);
    imm_.step(z_ned, has_z);

    TargetState s;
    s.pos = imm_.pos();
    s.vel = imm_.vel();
    s.accel = imm_.accel();
    s.valid = true;
    s.age_s = has_last_meas_t_
        ? std::max(0.0, static_cast<double>(t_ms - last_meas_t_ms_) / 1000.0)
        : 0.0;
    return s;
}

}  // namespace midcourse::estimator
