# 单机中制导试验台架构

## 运行边界

发布目标是任意 x86_64 Ubuntu 24.04 服务器。运行包只使用本机回环通信：不连接实装
飞控、不使用串口、不依赖 Gazebo GUI、旧地面站或固定设备 IP。浏览器仅访问
`control-api`；Zenoh、MAVLink、Gazebo Transport 和雷达 UDP 都不直接暴露给浏览器。

```text
浏览器 ── HTTP ── console-web ── control-api
                                      │
              ┌─────────────── Zenoh Router ───────────────┐
              │                                             │
            plane ◀──── GcsTarget ──── radar-bridge ◀── UDP radar_tracks
              │ MAVLink UDP                                ▲
              └──────────── PX4 SITL / 无头 Gazebo ─────── simulator
```

所有运行服务使用 `network_mode: host`，避免 PX4、MAVLink 与 Gazebo 的 UDP NAT；服务
自身绑定 `127.0.0.1`，只有 `target.web_bind` 可将控制台公开到局域网。

`labctl.py render` 会将启动者的 UID/GID 写入运行时环境；`control-api` 以该身份运行，
从而能在宿主机挂载的 `runtime/` 中原子写入任务状态，且无需放宽该目录的全局权限。

## 服务实现

| 服务 | 实现 | 运行职责 |
| --- | --- | --- |
| `simulator` | 当前 PX4 场景 02 与 Gazebo 资产快照 | 无头 Gazebo、PX4 SITL、靶机管理器、仿真雷达 |
| `plane-uav1` | 当前 `onboard/plane` 与 `libmidcourse_alg.so` | `AntiUav` 任务树、算法和 MAVLink 控制 |
| `radar-bridge` | 当前 `gcs_sim` 加 UDP 观测代理 | 友机过滤、`GcsTarget` 发布、真实靶机/飞机轨迹历史与转发统计 |
| `zenoh-router` | Zenoh 1.10.0 `zenohd` | 固定 TCP 端点 `127.0.0.1:7447` |
| `control-api` | Python HTTP 服务 | 场景编排、机载命令、就绪门槛、状态聚合和受限日志读取 |
| `console-web` | Nginx 静态页面 | 浏览器控制、三维态势与机载日志展示 |

`radar-bridge` 监听 `127.0.0.1:7790`，先记录 `small_target` 的 confirmed 航迹，再原样
转发给 `gcs_sim` 的内部端口 `7791`。因此 UI 中的目标历史与位置来自实际雷达 UDP，
而友机过滤与向 `plane` 发布仍由现有 `gcs_sim` 负责。

`gcs_sim` 已订阅的 `VehicleState` 同时被桥接进程提取为当前飞机状态和近期轨迹；它与
雷达位置一起由 `control-api` 换算为以雷达为原点的北、东、相对高度坐标。控制台内置
Canvas 三维投影，可旋转和缩放地查看飞机、靶机、各自轨迹和当前相对连线，不依赖外部
JavaScript 或 CDN。

`plane` 的 stdout/stderr 会追加到挂载目录中的 `runtime/logs/plane-uav1/plane.console.log`。
其中包含 spdlog 运行日志以及中制导算法库输出的 `[midcourse]` 诊断。浏览器通过
`control-api` 的固定日志端点增量读取该文件，不能指定宿主机路径，也不直接访问 Docker。

场景的真实雷达只允许 `1.0～2.0 Hz`。默认 `2 Hz`，所以 20 帧历史至少约 10 秒。
`mavlink_udp_base_port` 固定为 PX4 场景实际监听的 `14280`。同机运行的 `plane-uav1` 使用
`udpin://127.0.0.1:14030`，接收 PX4 onboard MAVLink 实例发送到远端端口 `14030` 的数据，
并根据数据报源地址向 PX4 的 `14280` 回传命令。两端不得同时绑定 `14280`，否则重启后会因
UDP socket 竞争出现间歇性飞控心跳超时和 PX4 `No connection to the GCS` 预检失败。

## 一键中制导门槛

`start_midcourse` 会异步执行：重置场景、等待 PX4/Gazebo 稳定、启动靶机和雷达、等待
其稳定，然后同时满足下列条件才下发 `AntiUav`：

1. 观测代理对同一 `small_target` 已收到不少于 `required_history_frames` 条严格递增时间戳；
2. `gcs_sim` 的有效扫描计数相对本次启动基线至少增加相同帧数，确认报文通过友机过滤；
3. `radar-bridge` 连续收到两份新鲜的、飞控链路为 `connected` 的 `VehicleState`，确认
   飞机仍在线且与飞控已连接。

控制 API 会在容器标准输出中记录每个稳定期、历史进度、机载状态确认、`AntiUav` ACK 与
机载 `TaskState` 确认；该流程不满足时会保持在 `preparing` 或 `failed`，不会把演示数据
当成飞控状态，也不会提前下发任务。

浏览器只能通过 `POST /api/v1/actions/start_midcourse` 传入可选的 `target_profile`，不得直接
访问 Gazebo Transport、Zenoh 或 MAVLink。该对象完整指定 `model`（`xiaomotuo` 或
`xiaobianfu`）、`direction`（`east_west` 或 `northeast_45`）、`speed_m_s`、
`altitude_msl_m` 和 `distance_m`；控制 API 与 simulator 会分别校验字段、型号速度范围、距离
`100～10000 m` 及有限数值，场景的 `target_manager` 再依据实际地形核验最低净空。未传入时使用
默认小摩托、从东向西、`40 m/s`、`100 m MSL`、`2000 m`。已接受的配置通过
`GET /api/v1/status` 的 `target_profile` 和 `task.target_profile` 回显。

`stop_task` 会先取消尚在准备的控制流程，防止旧线程继续下发 `AntiUav`，再向机载发送匹配
`taskId` 的 Stop。`reset_scenario` 同样先取消准备流程；若任务正在运行则先请求 Stop，随后才经
simulator 的本机受控 API 异步重置场景。浏览器应轮询组件状态直到 PX4/Gazebo 再次就绪，而不是将
重置请求接受视为场景已经恢复。

`control-api` 使用短生命周期的 `gcs_sim` 下发 Task 或 Command。每次控制 session 建立上行
订阅和存活标记后，会在发送前执行固定的 Zenoh 路由匹配稳定期，再只发送一次控制报文并等待
机载 Ack；不会因发现尚未完成而静默丢失首个控制报文。

## 构建与交付

`scripts/build_release.py` 使用已迁入 `sources/` 的真实 `onboard`、`common`、
`midcourse_alg` 和 x86_64 三方库；机载构建容器固定为 Ubuntu 22.04，因为这些构件的
ABI 目标是 `x64/ubuntu22.04`。脚本另外从构建机提供的真实 PX4 工作树和 Gazebo 资产
快照构建 `simulator` 镜像。最终产生六个 OCI tar、`images/manifest.json` 和与之匹配的
`config/images.ini`。

上游工作树是只读输入。构建脚本先将 PX4 与资产复制到本项目忽略的
`.release-context/`，`simulator` 镜像只在该副本中应用场景启动器 overlay；机载适配则仅
保留在 `sources/onboard` 的项目快照中。因此构建与运行均不会修改 PX4、Gazebo 或机载工程
的主分支。该 PX4 副本会在镜像内创建无远程地址的本地 Git 元数据，以满足 PX4 Makefile 的
工作树检查，并为随快照复制的子模块目录创建仅含空提交的本地 Git 元数据；构建过程禁止更新
子模块。

中制导不提供吊舱视频接口。镜像 overlay 仅在其资产快照中为两轴云台网关注入
`--disable-video`：保留 UDP 指令和遥测，跳过图像订阅、NVENC、RTP、RTSP 与视觉跟踪；原始
PX4 场景和 Gazebo 资产不受影响。

构建输入的提交与保留的 `onboard` 工作树状态记录在
[`sources/source-lock.ini`](../sources/source-lock.ini)。

## 算法开发工作流

开发工作区由 `midcourse_lab/`、`PX4-Autopilot/` 和 `px4-gazebo-assets/` 三部分组成。
`scripts/package_development_workspace.py` 以三者为只读输入，保留 `midcourse_alg`、`onboard`、
`common` 三个 plane 源码仓库的 Git 元数据，并排除其他 Git 元数据、构建
缓存、运行记录、镜像归档和 `.release-context/` 的可迁移源码快照，并在根目录写入
`development-lock.ini`。传入 `--runtime-images-dir` 时，它会在排除其他生成物的前提下，额外
校验并复制 `images/manifest.json` 声明的六份 OCI 归档，生成可运行的开发基线。根目录的
`development-baseline.ini` 以 SHA-256 绑定来源锁、镜像配置、运行清单和每份归档；它不替代团队的
源代码版本管理，也不替代纯运行发布清单。

`scripts/init_development_baseline.py` 先完成上述离线校验，再导入六个 OCI 镜像并核验其镜像
引用，最后只初始化开发工作区配置。新算法开发机因此不会在首次使用时下载或编译 PX4、Gazebo 或
六个服务。可选的 `plane` builder 缓存使用独立的基线清单条目与 `config/development.ini`；导入后
`build_dev_plane.py` 通过 `--cache-from` 使用它，缺失时安全降级。缓存绝不写入
`images/manifest.json`。

标准运行配置不请求 Docker `nvidia` runtime。视频链路被禁用后，目标机不需要 NVIDIA Container
Toolkit；WSL2 的 Gazebo 图形渲染由独立的 Compose 覆盖传入 `/dev/dxg` 与 `/usr/lib/wsl`，使用镜像内
的 Mesa D3D12 驱动，不经过 NVIDIA Container Toolkit。

修改 `sources/algorithm/midcourse_alg/` 或 `sources/onboard/` 时，
`scripts/build_dev_plane.py` 只构建 `services/flight/Dockerfile` 的 `plane` target。该 target
会重新编译 `libmidcourse_alg.so` 与 `plane`、执行其 CTest，并生成唯一的 `dev-*` 镜像引用。
脚本只更新 `config/images.ini` 的 `images.plane`，其余五个服务继续使用既有、已验证的镜像。
`scripts/reintegrate_plane.py` 在构建前停止活动任务，随后由 `labctl.py up` 重新生成运行时配置并仅
替换镜像变化的 `plane-uav1` 容器；PX4/Gazebo 仿真镜像和其他五个服务不参与构建。

对于不改变机载公共 ABI 的算法实现更新，还提供独立热替换路径。`algorithm-builder` Docker stage 是
不含项目源码的 Ubuntu 22.04 工具链镜像；构建机导出其 OCI 归档和仅含算法源码、`common_include` 的
SDK 后，外部开发机可离线构建算法产物。产物目录必须包含 `libmidcourse_alg.so` 与
`algorithm-artifact.ini`，后者记录库 SHA-256、SONAME 和两个公共 ABI 头的 SHA-256。

`plane` 镜像在构建时把对应 ABI 信息写入 `/opt/plane/algorithm-abi.ini`。启动入口仅在
`/opt/plane/algorithm-overlay/libmidcourse_alg.so` 存在时把该目录置于动态库搜索路径首位；否则继续使用
镜像内 `$ORIGIN/lib/libmidcourse_alg.so`。目标机的 `install_algorithm_artifact.py` 从当前 `plane` 镜像读取
ABI 清单，校验外部产物的 ELF/SONAME/哈希，并在该镜像内用 `ldd` 验证全部动态依赖。校验通过后，脚本
原子更新宿主机 `runtime/algorithm/`，仅强制重建 `plane-uav1`。安装器在任务处于 `preparing`、`running`
时默认拒绝重启；移除覆盖层会回到镜像内基线算法。该路径不在目标机构建 Docker 镜像，因此不依赖目标机的
Ubuntu 22.04 builder 层或 Docker 构建缓存。

`scripts/runtime_regression.py` 是运行态验收入口。默认只读取控制 API 的状态契约与就绪条件；
只有显式传入 `--start-midcourse` 才会重置仿真并发起一键中制导。每次检查都会写入 JSON 报告，
供算法版本、配置和运行结果一起归档。

部署端只导入这些 OCI 归档，不会在运行时下载 PX4、Gazebo、算法库或模型。`install.sh`
逐个校验 archive SHA-256 与导入后的 image reference；既有 `runtime/` 会移动成带时间戳的
备份，不会被直接删除。
