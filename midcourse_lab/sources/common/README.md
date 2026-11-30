# common

`common` 存放 anti-uav 各模块共同使用的头文件、接口契约和必要编译产物，
不承载模块内部实现或第三方依赖。

## 目录

```text
common_include/
├── geo_types.h                 地理位置等跨模块基础类型
├── message.h                   通信报文与 VehicleState 等共享模型
└── algorithm/
    └── midcourse_alg.h         中段制导 C++ 公共接口
```

## 维护规则

- 新增结构体前先搜索现有公共类型，语义相同或接近时统一为一套定义。
- 跨模块共享类型放在 `geo_types.h`、`message.h` 等公共模型头中。
- 某个算法专用的配置、输入、输出结构体放在该算法自己的接口头中，不额外
  创建 `*_types.h`。
- 算法公共类只暴露集成所需接口；实现状态使用 Pimpl 隔离，不在 common 中
  包含算法内部头。
- 修改公共接口时必须同步修改提供方、调用方及相关构建/测试说明。

## 中段制导

中段制导公共接口为 `common_include/algorithm/midcourse_alg.h`：

- 直接复用 `plane::model::GeoPoint` 和 `plane::model::VehicleState`；
- 提供 `plane::algorithm::TargetEstimator` 与 `MidcoursePlanner` 两个 Pimpl 类；
- 仅支持 C++ 直接链接 `libmidcourse_alg_x86.so` 或
  `libmidcourse_alg_3588.so`，不提供 Pluma 或 C ABI。
