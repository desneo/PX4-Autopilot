# hf2603_udp_bridge

`hf2603_udp_bridge` 是 `rocket_hf_2603` 组合机的独立 SITL 模块，接收经地面站复检外发的 HF-2603 32 字节原始状态帧（帧头 `0x55 0xAA 0x55`，帧长 `0x20`，信息标识 `0x90`，字节 4–31 累加和低 8 位校验），解析后发布到独立 uORB 主题 `dyt_hf2603_telemetry`（不发布到 `dyt_aisheng_telemetry` 或 `dyt_zhongke_telemetry`）。

## 运行方式

```sh
hf2603_udp_bridge start -p 9000
hf2603_udp_bridge status
listener dyt_hf2603_telemetry
hf2603_udp_bridge stop
```

## 单元测试

```bash
python3 src/modules/simulation/hf2603_udp_bridge/test_binary_parser.py
```
