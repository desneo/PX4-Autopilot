// 目标估计器组件：对 IMMFilter 的薄封装——补上时间戳管理与生命周期
// （未初始化拒绝更新），对外输出 TargetState。滤波状态由本组件内部
// 维持，调用层每拍只喂当前量测。
//
// 坐标约定与全库一致：内部一律 NED（参考点 = 起飞点），WGS84 <-> NED
// 转换在契约适配层（插件）完成，本组件零地理依赖。
#pragma once

#include <cstdint>
#include <vector>

#include "midcourse/estimator/imm.h"
#include "midcourse/types.h"

namespace midcourse::estimator {

class TargetEstimator {
public:
    explicit TargetEstimator(IMMFilter::Config cfg);

    /// 批量初始化：带时间戳的历史位置量测（NED），
    /// 少于 3 帧退化为单点初始化（见 IMMFilter::initializeHistory）。
    /// 初始化后以 Config.dt 为标称周期，不沿用历史量测间隔中位数。
    void init(const std::vector<TimedMeas>& hist);

    /// 一拍估计：has_z=false 表示数据链丢包（IMM 纯预测外推）。
    /// dt 由相邻两拍 t_ms 差推得，首拍用 Config.dt。
    TargetState update(const Vec3& z_ned, bool has_z, std::int64_t t_ms);

    bool initialized() const { return initialized_; }

private:
    IMMFilter imm_;
    double default_dt_;
    bool initialized_ = false;
    bool has_last_t_ = false;          // 滤波调用时间，用于 dt
    std::int64_t last_t_ms_ = 0;
    bool has_last_meas_t_ = false;     // 最近真实量测时间，用于估计龄期
    std::int64_t last_meas_t_ms_ = 0;
};

}  // namespace midcourse::estimator
