// plane::algorithm::TargetEstimator 门面实现：WGS84 <-> NED 转换 +
// 装配 midcourse::estimator::TargetEstimator（IMM 滤波核心）。
// 只做字段映射与坐标转换，不含估计算法（算法在 IMMFilter/estimator.h）。
#include "algorithm/midcourse_alg.h"

#include <cmath>
#include <utility>
#include <vector>

#include "mc_log.h"
#include "midcourse/estimator/estimator.h"
#include "midcourse/geo_convert.h"
#include "midcourse/types.h"

namespace plane::algorithm {
namespace mlog = midcourse::facade::log;

class TargetEstimator::Impl {
   public:
    bool init(const std::vector<TargetMeasurement>& history,
              const plane::model::GeoPoint& ned_ref, double update_dt_s,
              std::string& error) {
        if (inited_) {
            error = "重复初始化";
            mlog::estimatorInit(false, history.size(), update_dt_s, error);
            return false;
        }
        if (history.empty()) {
            error = "历史量测为空";
            mlog::estimatorInit(false, history.size(), update_dt_s, error);
            return false;
        }
        if (!std::isfinite(update_dt_s) || update_dt_s <= 0.0) {
            error = "update_dt_s 必须为有限正数";
            mlog::estimatorInit(false, history.size(), update_dt_s, error);
            return false;
        }
        // WGS84 -> NED（参考点 = 起飞点）
        std::vector<midcourse::estimator::TimedMeas> hist;
        hist.reserve(history.size());
        for (const auto& m : history) {
            double ned[3];
            midcourse::geo_to_ned(m.geo, ned_ref, ned);
            hist.push_back(midcourse::estimator::TimedMeas{
                static_cast<double>(m.timestamp_ms),
                {ned[0], ned[1], ned[2]}});
        }
        midcourse::estimator::IMMFilter::Config cfg;
        cfg.dt = update_dt_s;
        est_ = std::make_unique<midcourse::estimator::TargetEstimator>(cfg);
        est_->init(hist);
        ref_ = ned_ref;
        inited_ = true;
        mlog::estimatorInit(true, history.size(), update_dt_s, std::string());
        return true;
    }

    bool update(const TargetMeasurement& meas, TargetEstimate& out,
                std::string& error) {
        out = TargetEstimate{};  // 任何失败路径都不得留下旧有效估计
        if (!inited_ || !est_) {
            error = "未 init";
            mlog::estimatorUpdate(false, false, error);
            return false;
        }
        double ned[3];
        midcourse::geo_to_ned(meas.geo, ref_, ned);
        const midcourse::TargetState s =
            est_->update({ned[0], ned[1], ned[2]}, /*has_z=*/true,
                         meas.timestamp_ms);
        const bool finite =
            s.valid && std::isfinite(s.pos[0]) && std::isfinite(s.pos[1]) &&
            std::isfinite(s.pos[2]) && std::isfinite(s.vel[0]) &&
            std::isfinite(s.vel[1]) && std::isfinite(s.vel[2]);
        if (!finite) {
            error = "目标估计包含非有限值";
            mlog::estimatorUpdate(false, false, error);
            return false;
        }
        // 本接口在有真实量测时调用，因此输出龄期为 0；同一估计被后续
        // 制导拍复用时，由 MidcoursePlanner 按 dt 继续累计龄期。
        const double pos_ned[3] = {s.pos[0], s.pos[1], s.pos[2]};
        out.geo = midcourse::ned_to_geo(pos_ned, ref_);
        out.vn_m_s = s.vel[0];
        out.ve_m_s = s.vel[1];
        out.vd_m_s = s.vel[2];
        out.valid = true;
        out.timestamp_ms = meas.timestamp_ms;
        out.age_ms = 0;
        error.clear();
        mlog::estimatorUpdate(true, !logged_first_update_, std::string());
        logged_first_update_ = true;
        return true;
    }

   private:
    std::unique_ptr<midcourse::estimator::TargetEstimator> est_;  // init 后建立
    plane::model::GeoPoint ref_;  // NED 参考点（起飞点）
    bool inited_ = false;
    bool logged_first_update_ = false;
};

TargetEstimator::TargetEstimator() : impl_(std::make_unique<Impl>()) {}
TargetEstimator::~TargetEstimator() = default;
TargetEstimator::TargetEstimator(TargetEstimator&&) noexcept = default;
TargetEstimator& TargetEstimator::operator=(TargetEstimator&&) noexcept =
    default;

bool TargetEstimator::init(const std::vector<TargetMeasurement>& history,
                           const plane::model::GeoPoint& ned_ref,
                           double update_dt_s, std::string& error) {
    return impl_->init(history, ned_ref, update_dt_s, error);
}

bool TargetEstimator::update(const TargetMeasurement& meas,
                             TargetEstimate& out, std::string& error) {
    return impl_->update(meas, out, error);
}

}  // namespace plane::algorithm
