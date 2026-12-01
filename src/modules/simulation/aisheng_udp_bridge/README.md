# 艾晟/捷联原始遥测桥

`aisheng_udp_bridge` 是艾晟与 A2416A 捷联组合机共用的 SITL 模块，将经过协议校验的 104 字节原始状态帧发布到 `dyt_aisheng_telemetry`。`rocket_two_axis_pod` 继续使用独立的 JSON `dyt_udp_bridge`。

## 数据约定

- 只接受长度为104、帧头为 `55 AA`、长度字节为 `68` 且校验和正确的单帧 UDP 数据报；不接受 JSON。
- 字段以 `msg/DytAishengTelemetry.msg` 为准，严格按小端线格式和厂家倍率转换。
- `target_type`、`target_confidence`、`target_lon`、`target_lat`、`target_alt` 保留四元素数组。
- 经纬度使用原始 int32，单位 1e-7°；其余比例、单位和状态位按消息定义。
- uORB `timestamp` 由 PX4 `hrt_absolute_time()` 生成；`device_timestamp` 保留设备 uint32 毫秒。
- 默认监听 UDP 9000，可用 `-p` 指定；端口为独占绑定。

## 使用

```sh
aisheng_udp_bridge start -p 9000
aisheng_udp_bridge status
listener dyt_aisheng_telemetry
aisheng_udp_bridge stop
```

02 场景根据机型为艾晟和捷联选择此模块，并按飞机编号分配端口。机载程序或地面站的二进制转发按钮可将校验后的原始帧送入该端口；同一次验证只启用一个二进制来源。

## 验证

```sh
python3 src/modules/simulation/aisheng_udp_bridge/test_binary_parser.py
make px4_sitl_default
python3 src/modules/simulation/aisheng_udp_bridge/test_sitl_udp.py
```

测试编译实际解析器与发布函数，核对全部协议字段、四目标数组、符号与倍率、PX4 时间戳，以及长度、帧头和校验和拒绝逻辑。SITL 测试使用两个真实 PX4 实例核对逐机隔离、错误包不发布、独占端口和停止后释放。
