# 中科 D80 遥测桥

`zhongke_udp_bridge` 是中科组合机的独立 SITL 模块，将经过协议校验的32字节原始状态帧发布到已有 `dyt_zhongke_telemetry` uORB 主题。

## 数据约定

- 只接受长度为32、帧头为 `EE 16` 且校验和正确的单帧 UDP 数据报；不接受 JSON。
- 状态字节原样保留，角度、角速度、距离和倍率按厂家小端线格式转换为消息定义的物理单位。
- uORB `timestamp` 使用 PX4 `hrt_absolute_time()` 的启动后微秒。
- 默认独占监听 `0.0.0.0:9000`，可用 `-p` 覆盖；艾晟帧、截断帧和超长数据报均拒绝发布。

## 使用

```sh
zhongke_udp_bridge start -p 9000
zhongke_udp_bridge status
listener dyt_zhongke_telemetry
zhongke_udp_bridge stop
```

02 场景根据 `--aircraft-model rocket_zhongke_d80` 为每个 PX4 实例启动此模块，逐机监听 `9000 + aircraft_id - 1`。机载程序或地面站的二进制转发按钮可将校验后的原始帧送入该端口；同一次验证只启用一个二进制来源。

## 验证

```sh
python3 src/modules/simulation/zhongke_udp_bridge/test_binary_parser.py
make px4_sitl_default
python3 src/modules/simulation/zhongke_udp_bridge/test_sitl_udp.py
```

测试编译生产解析器、UDP 接收和发布函数，验证全部字段及倍率、PX4 时间戳、协议隔离、帧头与校验和、实际 UDP 截断处理、独占端口和发布失败状态。

`test_sitl_udp.py` 使用两个真实 PX4 SITL 实例和本地回环 UDP，验证逐机发布隔离、艾晟主题未发布、坏帧及超长包计数、独占端口和停止后释放。测试不启动 Gazebo 或飞行模块；没有仿真时钟推进时，lockstep 模式的 `hrt_absolute_time()` 为 0，测试按该时钟状态核对时间戳。
