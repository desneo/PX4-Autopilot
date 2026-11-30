# AGENTS.md — midcourse_alg 中制导算法库

## 项目定位

拦截无人机系统的**中段制导算法库**（目标估计 IMM + 规划式中制导）。
面向机载集成用户的说明在 `docs/机载集成说明.md`（本文件是面向
开发/AI 助手的仓库工作规则）。
两个交付面：

1. **对外集成面**：C++ Pimpl 门面 `plane::algorithm::TargetEstimator` +
   `plane::algorithm::MidcoursePlanner`（同一头文件
   `algorithm/midcourse_alg.h`），配 `libmidcourse_alg.so`。契约头的**唯一权威
   在 Aeroarx common 仓库** `common_include/`（本库 CMake 相对路径引用，
   `-DMIDCOURSE_COMMON_INCLUDE` 可覆盖）。**禁止**在别处维护契约头副本。
2. **仿真对拍面**：pybind 扩展 `midcourse_alg_cpp`（bindings/ +
   python/adapters.py），供 interceptor_sim 调参/诊断；不属于对外集成面，
   但可以新增调试暴露（不属于功能变更）。

## 硬规则

- **结构体唯一性**：跨模块共享类型只用 common 的
  `algorithm/midcourse_alg.h`（自包含，唯一契约头）；库内部类型（TargetState/PlanState/
  Guidance::Config 等）只在 `include/midcourse/` 内，不进契约。
  新结构体先判断归属：共享 → common；仅本算法 → 门面头或内部头，**不新建
  独立小头文件**。
- **Pimpl**：门面类零内部类型泄漏；两个类均不可拷贝、可移动，
  构造/析构/移动在 `src/facade/*.cpp` 定义。
- **坐标**：内部一律 NED（参考点 = 起飞点）；外部契约 WGS84 + NED；
  转换只在门面层（`geo_convert.h`）。
- **时序**：`MidcoursePlanner::update` 的 dt 恒为 `update_dt_s`
  （主程序调用周期），禁止用目标量测时间戳差分推 dt。
- **无 pluma、无 capi、无版本软链接**：历史形态已删除，勿回加。
- **仿真绑定与门面共享同一算法实现**（Guidance/IMM），改算法行为时
  两边同时可见；adapter 默认值与 `MidCourseConfig` 默认值须保持一致
  （调参默认值以仿真验证档为准）。

## 构建 / 测试 / 提交

```bash
# WSL 内（工作目录 /mnt/d/myProject/lanjiedan/midcourse_alg）
cmake -S . -B build && cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
python3 test/test_midcourse_alg.py

# 仿真回归（interceptor_sim 仓库）
python3 sim/single/l4_fullchain/run_full_chain.py --config configs/experiments/l4_head.yaml
```

- 机载交叉编译：`-DMIDCOURSE_BUILD_PYTHON=OFF` + toolchains/ 工具链文件。
- 提交前跑 `scripts/check_repos_status.sh` 看未提交/未推送状态。
- main 受保护：先 `git pull --rebase` 再 push；行尾 LF。
- 改动同时触及 common 契约头时，**两个仓库分别提交**，common 仓库推送
  需绕开缺失的 git-lfs 钩子：
  `git -c core.hookspath=/dev/null push origin main`

## 代码地图

| 路径 | 内容 |
|---|---|
| `src/facade/` | 门面 Pimpl 实现（契约翻译 + geo 转换 + 时序管理） |
| `src/estimator/` | IMM 滤波（imm.cpp）+ TargetEstimator 生命周期封装 |
| `src/planner/` | Guidance（阶段状态机/重规划/跟随）+ Basket + Planner + AttitudeResolver |
| `include/midcourse/` | 内部头（不安装到集成面） |
| `python/adapters.py` | 仿真适配：kwargs → Guidance::Config 全量映射 |
| `test/` | 门面冒烟 + pybind 扩展测试 |

## 常见陷阱

- `MidCourseConfig` 扩展调参项时：同步 `python/adapters.py` 的
  kwargs 映射与 `src/facade/midcourse_planner.cpp` 的
  `makeGuidanceConfig`，三处口径一致。
- Guidance 的 VehicleConfig 质量/阻力/拉力/倾角是标定档默认值，
  不进契约；改动需与飞控标定同步。
- 重规划/搜索参数（replan_*、t_scan_step、use_cost_search）与 MC 性能
  强相关，改动后用 l4_full 50 发对比墙钟。
