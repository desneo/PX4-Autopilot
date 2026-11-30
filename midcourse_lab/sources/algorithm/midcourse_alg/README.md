# midcourse_alg

无人机拦截系统**中段制导算法库**：目标估计（IMM 多模型滤波）+ 规划式中制导
（t_h 搜索 + Basket 交班几何 + 五次多项式轨迹 + 轨迹跟踪/跟随 + 姿态反解）。

## 对外集成面

集成方只依赖两样东西（均为**零第三方依赖**的纯头文件）：

| 产物 | 位置 | 说明 |
|---|---|---|
| `algorithm/midcourse_alg.h` | Aeroarx common 仓库 `common_include/` | Pimpl 集成门面：`TargetEstimator` + `MidcoursePlanner` 两个具体类与全部契约数据类型同头，自包含、零额外依赖（仅 `geo_types.h`） |
| `libmidcourse_alg.so` | 本仓库构建产物 | 算法实现，单文件无版本软链接 |

Aeroarx common 仓库（`common_include/`）是契约头的**唯一权威**；本仓库
CMake 会从当前 anti-uav 布局（`../../common/common_include`）及历史 WSL
多仓布局中查找，可用 `-DMIDCOURSE_COMMON_INCLUDE=<路径>` 覆盖。

```cpp
#include "algorithm/midcourse_alg.h"

plane::algorithm::TargetEstimator est;
est.init(history, ned_ref /*起飞点*/, 0.02, err);

plane::algorithm::MidcoursePlanner planner;
planner.setConfig(cfg, err);              // cfg: MidCourseConfig（含全部调参项）
// 每拍（须按 cfg.update_dt_s 固定周期）：
est.update(meas, te, err);                // 数据链量测 -> 目标估计
planner.update(ego, te, out, err);        // -> PX4 Offboard 指令
planner.notifyHandoverConfirmed(err);     // 末端接管确认（跟随段）
```

坐标约定：外部一律 WGS84 位置 + NED 速度（`geo` 参考点 = 起飞点），
WGS84 <-> NED 转换由库内部完成。`MidcoursePlanner::update` 的 dt 恒为
`MidCourseConfig::update_dt_s`（主程序调用周期），算法内时钟按该周期积分。

**机载集成详见 [docs/机载集成说明.md](docs/机载集成说明.md)**（交付物清单、
调用时序、三个必须遵守的约定、调参入口、异常处理）。

## 仓库结构

```
include/midcourse/    库内部头（estimator/ planner/ types.h geo_convert.h）
                      —— 仅供库与 pybind 绑定编译，不属于对外集成面
src/                  内部实现 + facade/（门面的 Pimpl 实现）
bindings/             pybind 扩展（midcourse_alg_cpp，仿真调参/诊断专用，
                      不属于对外集成面）
python/adapters.py    仿真适配层（interceptor_sim 使用）
test/                 门面契约冒烟测试（test_onboard_cpp_smoke.cpp）
scripts/              工具链/交叉编译/推送脚本
```

## 构建与测试（WSL）

```bash
cmake -S . -B build && cmake --build build -j$(nproc)   # 库 + pybind 扩展 + 测试
ctest --test-dir build --output-on-failure              # 门面冒烟测试
python3 test/test_midcourse_alg.py                      # pybind 扩展测试
```

- `MIDCOURSE_BUILD_PYTHON=ON`（默认）：构建 `midcourse_alg_cpp` pybind 扩展；
  **机载交叉编译必须 `-DMIDCOURSE_BUILD_PYTHON=OFF`**，避免 Python 进入部署依赖链。
- 交叉编译 aarch64（3588）使用 `cmake/toolchains/` 中的工具链文件，
  产物为单个 `libmidcourse_alg.so`。

## 已移除的历史形态

- Pluma 插件形态（`libmidcourse_alg_3588.so` + provider 注册）已删除；
- C ABI（`midcourse_capi.h`）已删除，集成统一走 C++ Pimpl 门面；
- 契约头本地副本（`lanjiedan/onboard_api/`）已删除，以 Aeroarx common 为唯一权威；
- 发布包不打版本号软链接。

## 仿真对拍

[interceptor_sim](../interceptor_sim) 通过 `midcourse_alg_cpp` pybind 扩展
直接驱动内部类（Guidance/IMM/Basket/Planner）做调参与蒙特卡洛验证，
与门面共享同一份算法实现；仿真 yaml 的 `midcourse_kwargs` 键与
`MidCourseConfig` 调参项一一对应。
