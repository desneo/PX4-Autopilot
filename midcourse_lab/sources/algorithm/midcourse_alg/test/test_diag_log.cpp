// 诊断日志回归测试：验证信封字段、sink 注入，以及门面运行期确实产出
// 1 Hz 快照（SNAP）。只校验"日志契约"本身，不校验算法数值。
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <vector>

#include "algorithm/midcourse_alg.h"
#include "midcourse/diag_log.h"

namespace dlog = midcourse::diag;

namespace {

std::vector<std::string> g_lines;

void sink(void*, const char* line, std::size_t len) {
    g_lines.emplace_back(line, len);
}

bool contains(const std::string& line, const std::string& token) {
    return line.find(token) != std::string::npos;
}

bool anyContains(const std::string& token) {
    for (const auto& l : g_lines) {
        if (contains(l, token)) return true;
    }
    return false;
}

}  // namespace

int main() {
    // 首次日志调用前固定档位，避免外部环境变量让断言失效。
#ifdef _WIN32
    _putenv_s("MC_LOG_PROFILE", "basic");
#else
    setenv("MC_LOG_PROFILE", "basic", 1);
#endif
    dlog::setSink(&sink, nullptr);

    dlog::event("ut", "EVT", dlog::Level::Info,
                {dlog::f("a", 1), dlog::f("b", true)});
    if (g_lines.empty()) {
        std::printf("FAIL: 注入 sink 未收到事件\n");
        return 1;
    }
    const std::string& first = g_lines.back();
    for (const char* token :
         {"v=1", "seq=", "ts=", "wts=", "mod=ut", "evt=EVT", "lvl=I",
          "inst=", "a=1", "b=1"}) {
        if (!contains(first, token)) {
            std::printf("FAIL: 信封缺少 %s -> %s\n", token, first.c_str());
            return 1;
        }
    }

    // 门面快照：连续调用累计真实时间 >= 1 s 后必须出现 SNAP。
    std::string err;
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
        std::printf("FAIL: estimator init: %s\n", err.c_str());
        return 1;
    }

    plane::algorithm::MidcoursePlanner planner;
    plane::algorithm::MidCourseConfig cfg{};
    cfg.max_horizontal_speed_m_s = 15.0;
    cfg.max_climb_speed_m_s = 5.0;
    cfg.max_descent_speed_m_s = 5.0;
    cfg.update_dt_s = 0.02;
    if (!planner.setConfig(cfg, err)) {
        std::printf("FAIL: setConfig: %s\n", err.c_str());
        return 1;
    }

    plane::algorithm::TargetMeasurement meas = hist.back();
    plane::model::VehicleState ego{};
    ego.startPos = anchor;
    ego.geoPos = anchor;

    const auto t0 = std::chrono::steady_clock::now();
    long long stamp = 6000;
    while (std::chrono::steady_clock::now() - t0 <
           std::chrono::milliseconds(1100)) {
        plane::algorithm::TargetEstimate te{};
        meas.timestamp_ms = stamp;
        if (!est.update(meas, te, err)) {
            std::printf("FAIL: estimator update: %s\n", err.c_str());
            return 1;
        }
        plane::algorithm::MidCourseOutput out{};
        if (!planner.update(ego, te, out, err)) {
            std::printf("FAIL: planner update: %s\n", err.c_str());
            return 1;
        }
        stamp += 20;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    if (!anyContains("evt=SNAP")) {
        std::printf("FAIL: 1.1 s 内未产出 SNAP 快照\n");
        return 1;
    }
    if (!anyContains("evt=CFG")) {
        std::printf("FAIL: 未产出 CFG 配置事件\n");
        return 1;
    }
    std::printf("DIAG LOG OK (%zu lines)\n", g_lines.size());
    return 0;
}
