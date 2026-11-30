// 冒烟测试：机载侧 C++ 调用方式的编译/链接/运行验证。
// 只使用对外契约头（common_include）与 libmidcourse_alg.so，不引用库
// 内部头文件。覆盖门面全链路：估计器 init/update -> 规划器
// setConfig/update/notifyHandoverConfirmed。
#include <cstdio>
#include <string>
#include <vector>

#include "algorithm/midcourse_alg.h"

int main() {
    std::string err;

    // 估计器：构造 + 批量初始化（给 5 帧合成历史）+ 一拍估计
    plane::algorithm::TargetEstimator est;
    std::vector<plane::algorithm::TargetMeasurement> hist;
    plane::model::GeoPoint anchor{39.0, 117.0, 100.0, 150.0};
    for (int i = 0; i < 5; ++i) {
        plane::algorithm::TargetMeasurement m{};
        m.geo.latitude = 39.001 + 0.0001 * i;
        m.geo.longitude = 117.0;
        m.geo.height = 100.0;
        m.geo.altitude = 150.0;
        m.timestamp_ms = 1000LL * i;
        hist.push_back(m);
    }
    if (!est.init(hist, anchor, 0.02, err)) {
        std::printf("estimator init rejected: %s\n", err.c_str());
        return 1;
    }
    plane::algorithm::TargetMeasurement meas = hist.back();
    meas.timestamp_ms = 6000;
    plane::algorithm::TargetEstimate te{};
    if (!est.update(meas, te, err)) {
        std::printf("estimator update rejected: %s\n", err.c_str());
        return 1;
    }
    std::printf("estimate valid=%d vn=%.2f\n", static_cast<int>(te.valid),
                te.vn_m_s);

    // 规划器：构造 -> 配置 -> 一拍更新（消费估计器输出）
    plane::algorithm::MidcoursePlanner planner;
    plane::algorithm::MidCourseConfig cfg{};
    cfg.max_horizontal_speed_m_s = 15.0;
    cfg.max_climb_speed_m_s = 5.0;
    cfg.max_descent_speed_m_s = 5.0;
    cfg.update_dt_s = 0.02;
    if (!planner.setConfig(cfg, err)) {
        std::printf("setConfig rejected: %s\n", err.c_str());
        return 1;
    }
    plane::model::VehicleState ego{};
    ego.startPos = anchor;
    ego.geoPos = anchor;
    plane::algorithm::MidCourseOutput out{};
    if (!planner.update(ego, te, out, err)) {
        std::printf("update rejected: %s\n", err.c_str());
        return 1;
    }
    std::printf("eta=%.2f following=%d\n", out.eta_seconds,
                static_cast<int>(out.following));
    if (planner.notifyHandoverConfirmed(err)) {
        std::printf("unexpected handover confirm acceptance\n");
        return 1;
    }
    std::printf("SMOKE OK\n");
    return 0;
}
