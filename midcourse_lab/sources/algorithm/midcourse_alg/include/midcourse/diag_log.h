// 算法内部诊断日志：结构化单行输出 + 可替换 sink。
//
// 设计边界：
//   - 本模块只负责“记录格式、级别过滤、序号/时间基准、输出 sink”。
//   - 不承担机载业务日志的职责；机载可把 sink 接到自己的 spdlog。
//   - 不是公开契约头：不安装、不暴露给调用方，算法业务代码不直接依赖
//     spdlog。
//
// 运行期开关（首次使用时读取一次环境变量）：
//   MC_LOG_PROFILE=off|basic|diag   默认 basic
//   MC_LOG_LEVEL=info|warn|error    默认 info
//   MC_LOG_SINK=stderr|file|spdlog  默认 stderr
//   MC_LOG_FILE=<path>              默认 midcourse_alg.log
//   MC_LOG_INSTANCE=<int>           默认 0
//
// spdlog 后端仅在编译期 MIDCOURSE_WITH_SPDLOG=ON 时可用；未编译时回退
// stderr。sink 注入接口用于后续机载适配，不要求算法链接 spdlog。
#pragma once

#include <cstddef>
#include <initializer_list>
#include <string>
#include <vector>

namespace midcourse::diag {

enum class Level { Info = 0, Warn = 1, Error = 2 };

enum class Profile { Off, Basic, Diag };

// 一条 key=value 字段。value 由调用点格式化，写入前会做空格转义。
struct Field {
    const char* key = "";
    std::string value;
};

inline Field f(const char* key, const char* value) {
    return Field{key, value == nullptr ? "" : value};
}

inline Field f(const char* key, const std::string& value) {
    return Field{key, value};
}

inline Field f(const char* key, bool value) {
    return Field{key, value ? "1" : "0"};
}

Field f(const char* key, int value);
Field f(const char* key, long value);
Field f(const char* key, long long value);
Field f(const char* key, unsigned value);
Field f(const char* key, double value, int precision = 3);

// 当前档位与级别是否允许输出。
Profile profile();
bool enabled(Level level = Level::Info);

// 结构化事件：自动追加 v/seq/ts/wts/mod/evt/lvl/inst 信封。
void event(const char* module, const char* name, Level level,
           const std::vector<Field>& fields);

void event(const char* module, const char* name, Level level,
           std::initializer_list<Field> fields);

// sink 注入：非空时覆盖内置 sink。回调应快速返回，不得回调本模块。
using SinkFn = void (*)(void* user, const char* line, std::size_t len);
void setSink(SinkFn fn, void* user);

}  // namespace midcourse::diag
