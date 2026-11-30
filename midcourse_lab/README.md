# midcourse_lab

面向 x86_64 Ubuntu 24.04 的单机中制导仿真发布工程。它在一台主机上运行 PX4/Gazebo
无头场景、机载 `plane`、Zenoh、真实雷达 UDP 桥接、控制 API 和浏览器控制台。

## 构建发布包

构建机必须拥有 Docker、当前 PX4 工作树和对应的 `px4-gazebo-assets` 工作树。机载源码、
算法源码和 x86_64 三方依赖已经位于 `sources/`。以下命令生成离线 OCI 镜像和清单：

```bash
python3 scripts/build_release.py \
  --px4-dir /path/to/PX4-Autopilot \
  --assets-root /path/to/px4-gazebo-assets \
  --jobs 2 \
  --version 20261103
```

`--jobs` 控制镜像内 C++ 与 PX4 编译并行数，默认值为 `2`；内存紧张的构建机可设为 `1`。

若本次完整构建还要作为算法开发基线，可附加 `--export-plane-build-cache`。这会额外导出
`plane` 的 builder 镜像缓存，供开发机的增量 `plane` 构建使用；它不写入
`images/manifest.json`，也不属于纯运行发布包。

Zenoh Router 的上游归档由构建脚本在宿主机下载并以 SHA-256 校验后传入 Docker，而非让构建
容器直接访问 GitHub。因此宿主机已配置的 `HTTP_PROXY` / `HTTPS_PROXY` 会被 `curl` 自动使用，
适用于 WSL 本机回环代理。Docker daemon 仍需具备拉取基础镜像的网络访问能力。

PX4、Gazebo 资产以及上游机载工程均作为只读构建输入：脚本只会把它们复制到
`midcourse_lab/.release-context/`，随后在该副本内应用本项目的运行时适配。不得向原 PX4、
Gazebo 或机载工程的主分支回写代码或配置。

中制导镜像固定禁用两轴吊舱的视频输出：保留云台 UDP 指令与遥测，但不订阅图像、不启动
NVENC、RTP 或 RTSP，也不提供吊舱视觉跟踪能力。该限制仅写入镜像内的 PX4 与资产快照；
构建机上的 PX4 和 `px4-gazebo-assets` 行为保持不变。

构建完成后，`images/manifest.json`、镜像 tar 和 `config/images.ini` 组成部署包的镜像部分。
随后生成不含源码与构建上下文的最小部署目录：

```bash
python3 scripts/package_release.py
```

发布端不需要 PX4 源码、资产仓或构建工具链。

## plane 源码开发

算法开发机使用开发基线包，而不是 `dist/` 下的运行发布包。开发基线包含
`midcourse_lab/`、PX4 工作树、`px4-gazebo-assets` 工作树，以及已校验、可直接导入的六份
运行 OCI 镜像。新开发机执行 `scripts/init_development_baseline.py` 导入镜像并初始化后即可启动，
不需要首次重新下载或编译 PX4、Gazebo 和六个服务。开发包保留 `midcourse_alg`、`onboard`、
`common` 的 Git 元数据；算法从真实源更新，机载与公共源码从 56 的集成基线更新。修改
`midcourse_alg` 或 `onboard` 后执行 `scripts/reintegrate_plane.py`，统一完成编译、CTest 和
`plane-uav1` 替换，不会重建 PX4/Gazebo 或其他五个服务。

开发工作区迁移、增量构建、运行态验收与完整发布的固定流程见
[`docs/DEVELOPMENT.md`](docs/DEVELOPMENT.md)。

算法实现也可在独立的 Ubuntu 22.04 SDK 构建器中编译为受校验的
`libmidcourse_alg.so` 产物。目标机仅安装该产物并重启 `plane-uav1`，无需在目标机保留算法源码、
`ubuntu:22.04` 构建基础镜像或 Docker 构建缓存；公共 ABI 或机载程序发生变化时仍须重新构建 `plane`
镜像。具体交付流程见 [`docs/DEVELOPMENT.md`](docs/DEVELOPMENT.md)。

## 部署

在 Ubuntu 24.04 x86_64 目标服务器解压完整发布包后执行：

```bash
sudo ./install.sh
midcourse-lab status
```

安装器在线模式自动安装 Docker Engine 与 Compose；`--offline` 要求发布包同时提供 Docker
本地 APT 仓库和 `images/manifest.json` 声明的 OCI 归档；离线模式不会读取宿主机配置的网络软件源。
首次会从 `config/lab.example.toml` 生成
`config/lab.toml`。安装器会把发起 `sudo` 的用户加入 `docker` 组，并把运行目录交给该用户，后续
管理命令无需 `sudo`。部署人员通常只需要调整 `target.web_bind`；所有内部端点均为回环地址。

在 WSL2 中，`labctl.py` 会自动叠加 WSL 图形覆盖配置，将 `/dev/dxg` 与
`/usr/lib/wsl/lib` 传给 Gazebo 容器；无头场景中的相机渲染仍需要这套 D3D12 图形运行时。
标准运行配置不请求 Docker `nvidia` runtime，也不需要 NVIDIA Container Toolkit。

常用命令：

```bash
midcourse-lab up
midcourse-lab status
midcourse-lab logs
midcourse-lab down
```

不要手工编辑 `runtime/`；它由 `python3 scripts/labctl.py render` 生成。完整链路和启动
门槛见 [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)。目标机首次部署、日常启停、同机算法编译、
热替换与回退命令见 [`docs/TARGET_DEPLOYMENT.md`](docs/TARGET_DEPLOYMENT.md)。
