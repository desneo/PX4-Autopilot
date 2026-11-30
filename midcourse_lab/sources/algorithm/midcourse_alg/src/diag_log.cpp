#include "midcourse/diag_log.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>

#if defined(MIDCOURSE_HAVE_SPDLOG)
#include <spdlog/spdlog.h>
#endif

namespace midcourse::diag {
namespace {

struct Config {
    Profile profile = Profile::Basic;
    Level min_level = Level::Info;
    std::string sink = "stderr";  // stderr/file/spdlog
    std::string file;
    int instance = 0;
};

struct State {
    std::mutex mu;
    Config cfg;
    bool configured = false;
    long long seq = 0;
    std::chrono::steady_clock::time_point start =
        std::chrono::steady_clock::now();
    std::FILE* file = nullptr;
    SinkFn sink = nullptr;
    void* sink_user = nullptr;
#if defined(MIDCOURSE_HAVE_SPDLOG)
    std::shared_ptr<spdlog::logger> spdlog_logger;
#endif
};

State& state() {
    static State s;
    return s;
}

std::once_flag& onceFlag() {
    static std::once_flag flag;
    return flag;
}

std::string envOr(const char* key, const char* fallback) {
    const char* v = std::getenv(key);
    return v == nullptr || v[0] == '\0' ? std::string(fallback) : v;
}

Profile parseProfile(const std::string& v) {
    if (v == "off" || v == "OFF") return Profile::Off;
    if (v == "diag" || v == "DIAG") return Profile::Diag;
    return Profile::Basic;
}

Level parseLevel(const std::string& v) {
    if (v == "error" || v == "ERROR") return Level::Error;
    if (v == "warn" || v == "WARN") return Level::Warn;
    return Level::Info;
}

const char* levelTag(Level level) {
    switch (level) {
        case Level::Warn:
            return "W";
        case Level::Error:
            return "E";
        default:
            return "I";
    }
}

std::string sanitize(const std::string& value) {
    std::string out;
    out.reserve(value.size());
    for (char c : value) {
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            out.push_back('_');
        } else {
            out.push_back(c);
        }
    }
    // 单字段上限，避免异常长字符串破坏单行格式。
    if (out.size() > 512U) out.resize(512U);
    return out;
}

void configureImpl() {
    State& s = state();
    s.configured = true;

    const std::string profile_env = envOr("MC_LOG_PROFILE", "basic");
    s.cfg.profile = parseProfile(profile_env);
    s.cfg.min_level = parseLevel(envOr("MC_LOG_LEVEL", "info"));
    s.cfg.sink = envOr("MC_LOG_SINK", "stderr");
    s.cfg.file = envOr("MC_LOG_FILE", "midcourse_alg.log");
    s.cfg.instance = std::atoi(envOr("MC_LOG_INSTANCE", "0").c_str());

    // 未编译 spdlog 时明确回退 stderr，避免静默无日志。
    if (s.cfg.sink == "spdlog") {
#if !defined(MIDCOURSE_HAVE_SPDLOG)
        s.cfg.sink = "stderr";
#endif
    }

    if (s.cfg.profile != Profile::Off && s.cfg.sink == "file") {
        s.file = std::fopen(s.cfg.file.c_str(), "a");
        if (s.file == nullptr) {
            s.cfg.sink = "stderr";
        }
    }

#if defined(MIDCOURSE_HAVE_SPDLOG)
    if (s.cfg.profile != Profile::Off && s.cfg.sink == "spdlog") {
        const std::string name = envOr("MC_LOG_SPDLOG_LOGGER", "");
        if (!name.empty()) s.spdlog_logger = spdlog::get(name);
        if (!s.spdlog_logger) s.spdlog_logger = spdlog::default_logger();
        if (!s.spdlog_logger) s.cfg.sink = "stderr";
    }
#endif
}

void ensureConfigured() {
    std::call_once(onceFlag(), configureImpl);
}

void writeLine(State& s, Level level, const std::string& line) {
    if (s.sink != nullptr) {
        s.sink(s.sink_user, line.c_str(), line.size());
        return;
    }
#if defined(MIDCOURSE_HAVE_SPDLOG)
    if (s.cfg.sink == "spdlog" && s.spdlog_logger) {
        spdlog::level::level_enum lvl = spdlog::level::info;
        if (level == Level::Warn) lvl = spdlog::level::warn;
        if (level == Level::Error) lvl = spdlog::level::err;
        s.spdlog_logger->log(
            lvl, spdlog::string_view_t(line.data(), line.size()));
        return;
    }
#endif
    if (s.cfg.sink == "file" && s.file != nullptr) {
        std::fwrite(line.data(), 1U, line.size(), s.file);
        std::fputc('\n', s.file);
        std::fflush(s.file);
        return;
    }
    std::fwrite(line.data(), 1U, line.size(), stderr);
    std::fputc('\n', stderr);
    std::fflush(stderr);
}

}  // namespace

Field f(const char* key, int value) {
    return Field{key, std::to_string(value)};
}

Field f(const char* key, long value) {
    return Field{key, std::to_string(value)};
}

Field f(const char* key, long long value) {
    return Field{key, std::to_string(value)};
}

Field f(const char* key, unsigned value) {
    return Field{key, std::to_string(value)};
}

Field f(const char* key, double value, int precision) {
    if (!std::isfinite(value)) {
        return Field{key, std::isnan(value) ? "nan" : (value < 0.0 ? "-inf" : "inf")};
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", precision, value);
    return Field{key, buf};
}

Profile profile() {
    ensureConfigured();
    State& s = state();
    std::lock_guard<std::mutex> lock(s.mu);
    return s.cfg.profile;
}

bool enabled(Level level) {
    ensureConfigured();
    State& s = state();
    std::lock_guard<std::mutex> lock(s.mu);
    if (s.cfg.profile == Profile::Off) return false;
    return static_cast<int>(level) >= static_cast<int>(s.cfg.min_level);
}

void event(const char* module, const char* name, Level level,
           const std::vector<Field>& fields) {
    ensureConfigured();
    State& s = state();
    std::lock_guard<std::mutex> lock(s.mu);
    if (s.cfg.profile == Profile::Off) return;
    if (static_cast<int>(level) < static_cast<int>(s.cfg.min_level)) return;

    const auto steady_now = std::chrono::steady_clock::now();
    const double ts =
        std::chrono::duration<double>(steady_now - s.start).count();
    const auto wall_now = std::chrono::system_clock::now();
    const long long wts = std::chrono::duration_cast<std::chrono::milliseconds>(
                              wall_now.time_since_epoch())
                              .count();

    std::ostringstream os;
    os << "v=1 seq=" << (++s.seq) << " ts=" << std::fixed
       << std::setprecision(3) << ts << " wts=" << wts
       << " mod=" << module << " evt=" << name
       << " lvl=" << levelTag(level) << " inst=" << s.cfg.instance;
    for (const Field& field : fields) {
        os << ' ' << field.key << '=' << sanitize(field.value);
    }
    writeLine(s, level, os.str());
}

void event(const char* module, const char* name, Level level,
           std::initializer_list<Field> fields) {
    event(module, name, level, std::vector<Field>(fields));
}

void setSink(SinkFn fn, void* user) {
    ensureConfigured();
    State& s = state();
    std::lock_guard<std::mutex> lock(s.mu);
    s.sink = fn;
    s.sink_user = user;
}

}  // namespace midcourse::diag
