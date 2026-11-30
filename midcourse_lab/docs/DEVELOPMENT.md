# plane 源码开发工作流

## 目标与边界

本工程的开发机用于更新和修改 `sources/algorithm/midcourse_alg/`、`sources/onboard/`，构建新
`plane` 镜像，在无头 PX4/Gazebo 场景中验收，并在需要时生成可部署发布包。

开发工作区固定包含三份输入：

```text
<workspace>/
├── midcourse_lab/
├── PX4-Autopilot/
└── px4-gazebo-assets/
```

`midcourse_lab` 是唯一允许修改的工程目录。PX4 和 Gazebo 资产是只读仿真输入；构建脚本只会在
`.release-context/` 副本中处理它们。日常 plane 开发允许修改 `midcourse_alg` 与 `onboard`，
`common` 通常只随 56 的基线更新；不得修改随包 PX4 或 Gazebo 资产工作树。

开发包只保留 `midcourse_alg`、`onboard`、`common` 三个源码仓库的 Git 元数据，排除项目外层、PX4
和 Gazebo 的 Git 元数据。`development-lock.ini` 记录 PX4、资产和 `sources/source-lock.ini` 的来源
状态，并以稳定的算法源码树 SHA-256 锁定初始 `midcourse_alg` 内容。

目标机的更新源由 `config/development-sources.ini` 固定：`midcourse_alg.origin` 指向真正的算法源
`git@192.168.1.66:caoyuhui/midcourse_alg.git`；`onboard.origin` 和 `common.origin` 指向 56 的本项目
源码仓库。`onboard` 使用 56 上的 `midcourse-lab/integration` 集成分支；真实上游仅保留为
`upstream` 来源标识，不会由脚本推送。

`192.168.1.66` 的仓库由 GitLab 提供。登录该设备操作系统时使用 `aeroarx`，但 GitLab SSH clone
地址固定使用服务账户 `git`；GitLab 根据目标机注册的 SSH public key 识别实际用户及仓库权限。

面向新算法开发机分发时，必须制作“开发基线包”：除三份源码快照外，它还携带与
`config/images.ini` 一一对应的六份运行 OCI 归档。根目录的 `development-baseline.ini` 是开发
基线专用校验清单，记录来源锁、镜像配置、运行清单和每个归档的 SHA-256。它独立于运行发布的
`images/manifest.json`，不会改变运行发布包的语义。

## 创建可迁移开发工作区

在拥有完整三份输入、且已完成一次稳定完整构建的构建机上执行。输出目录必须不存在，且不能位于
任一输入工作树内。先生成或确认当前版本的六份运行镜像：

```bash
cd /path/to/midcourse_lab
python3 scripts/build_release.py \
  --px4-dir /path/to/PX4-Autopilot \
  --assets-root /path/to/px4-gazebo-assets \
  --jobs 2 \
  --version dev-base-001 \
  --export-plane-build-cache
```

完整构建只在制作基线的构建机执行；新的算法开发机不会运行这一步。随后使用相同、已稳定的
`images/` 输出创建基线：

```bash
cd /path/to/midcourse_lab
python3 scripts/package_development_workspace.py \
  --px4-dir /path/to/PX4-Autopilot \
  --assets-root /path/to/px4-gazebo-assets \
  --runtime-images-dir images \
  --plane-build-cache images/plane-build-cache-release-dev-base-001.tar \
  --plane-build-cache-reference midcourse-lab/plane-builder-cache:release-dev-base-001 \
  --output /data/midcourse-lab-dev-base-001
```

`--plane-build-cache` 两项可省略；省略时基线仍可完整运行，只是首次增量构建 `plane` 无法复用
builder 缓存。缓存归档是基线专用条目，绝不写入运行镜像清单。若只需要源码快照，可不传
`--runtime-images-dir`，此时不会生成 `development-baseline.ini`，也不应将该输出交给新开发机
作为可运行基线。

输出布局如下：

```text
/data/midcourse-lab-dev-base-001/
├── development-baseline.ini
├── development-lock.ini
├── midcourse_lab/
│   ├── images/                 # manifest.json + 六份运行 OCI 归档
│   └── config/development.ini  # 仅在携带可选 plane 缓存时存在
├── PX4-Autopilot/
└── px4-gazebo-assets/
```

打包脚本不会写入三份输入，且会排除外层/PX4/Gazebo 的 `.git`、`build`、`logs`、缓存、Python 虚拟环境、
`.release-context/`、`dist/`、`runtime/` 和本机 `config/lab.toml`、`config/development.ini`。只有通过
`--runtime-images-dir` 显式指定并校验的 `images/manifest.json` 与六份 OCI 归档会被复制；其他
`images/` 内容一律不带入；三个 plane 源码仓库的 `.git` 会保留。脚本还会把能映射到三份输入树的绝对/跨树符号链接重写为 bundle 内
相对链接，并拒绝无法迁移的外部链接。可先验证路径、镜像清单和排除计划：

```bash
python3 scripts/package_development_workspace.py \
  --px4-dir /path/to/PX4-Autopilot \
  --assets-root /path/to/px4-gazebo-assets \
  --runtime-images-dir images \
  --output /data/midcourse-lab-dev \
  --dry-run
```

复制该目录到开发机后，先查看 `development-lock.ini`，确认 PX4 和资产的 `git_head`、
`git_dirty`、`changed_paths_json` 符合预期。若要在不接触 Docker 的情况下复核基线，可执行：

```bash
cd /data/midcourse-lab-dev-base-001/midcourse_lab
python3 scripts/init_development_baseline.py --verify-only --verify-pristine-algorithm
```

`--verify-pristine-algorithm` 仅适用于刚解包的基线；开始算法迭代后，算法树哈希变化是正常现象。

## 首次导入与启动

开发机需要 x86_64、Docker、Docker Compose v2，以及足够的磁盘和内存运行 PX4/Gazebo。
中制导镜像不启动图像订阅、NVENC、RTP 或 RTSP，因此标准运行配置不请求 NVIDIA Docker runtime，
也不需要安装 NVIDIA Container Toolkit。无头 Gazebo 仍需要可用的图形运行时。

WSL2 开发机还必须有可用的 `/dev/dxg` 和 `/usr/lib/wsl/lib`。`labctl.py` 会自动叠加
`compose/compose.wsl.yaml`，把 WSL vGPU 与 D3D12 用户态库传入 simulator；无需手工编辑 Compose
或 `runtime/`。发布镜像已经包含 Mesa D3D12 渲染驱动，因此目标机只需导入随基线携带的更新镜像。
目标机允许在首次部署时联网安装 Git、CA 证书和 OpenSSH 客户端。Docker 仍按目标机现有方式提供：

```bash
sudo python3 scripts/install_development_host_dependencies.py
```

首次使用开发基线会校验三个源码仓库、配置更新源并导入随包镜像，不下载、不构建 PX4/Gazebo 或
六个服务：

```bash
cd /data/midcourse-lab-dev-base-001/midcourse_lab
python3 scripts/init_development_baseline.py
python3 scripts/labctl.py doctor
python3 scripts/labctl.py up
```

初始化脚本会先验证 `development-baseline.ini`、`config/images.ini`、运行镜像清单与每个归档的
SHA-256，以及三个源码仓库的 Git 元数据；全部通过后会配置远程地址，再逐个执行 `docker load` 并以
`docker image inspect` 核验镜像引用。它只运行
开发工作区的 `labctl.py init`，不会调用纯运行发布包的 `install.sh`，也不会覆盖已有 `lab.toml`。
若没有开发基线包，才可在拥有完整源码和网络/构建条件的机器上按上一节的 `build_release.py`
命令执行一次完整构建。

首次执行 `init` 后，根据目标机实际访问方式检查 `config/lab.toml` 的
`target.web_bind`。不得手工编辑 `runtime/`，它由 `labctl.py render` 生成。

## 更新与修改 plane 源码

按需从约定源更新仓库。更新前必须保持对应工作树干净，脚本使用 rebase 保留本地提交：

```bash
python3 scripts/update_plane_sources.py --repo midcourse_alg
python3 scripts/update_plane_sources.py --repo onboard
# 需要同步公共契约时：
python3 scripts/update_plane_sources.py --repo common
```

在 `sources/algorithm/midcourse_alg/` 或 `sources/onboard/` 中修改代码。未提交修改可以直接构建；准备
再次拉取前应使用中文提交信息提交，或先执行 `git stash`。

## 一键重编译、测试与替换 plane

修改任意 `midcourse_alg` 或 `onboard` 代码后统一执行：

```bash
python3 scripts/reintegrate_plane.py --jobs 2
```

该入口会显示三个阶段：检测并停止活动任务；调用 `build_dev_plane.py` 重编译算法与机载程序并运行
算法/机载 CTest；执行 `labctl.py up` 应用新的唯一 `dev-*` plane 镜像并显示状态。它不会调用
`labctl.py down`，也不会构建 PX4/Gazebo、Zenoh、雷达桥接、控制 API 或 Web 镜像。Compose 只会重建
镜像引用发生变化的 `plane-uav1`，其他五个运行容器保持原有镜像。

需要固定 tag 时可显式指定：

```bash
python3 scripts/reintegrate_plane.py --tag dev-guidance-001 --jobs 2
```

构建缓存存在时 `build_dev_plane.py` 自动使用；缓存缺失时安全退化为普通构建。可先演练：

```bash
python3 scripts/reintegrate_plane.py --tag dev-guidance-001 --jobs 2 --dry-run
```

重集成后先执行只读就绪检查：

   ```bash
   python3 scripts/runtime_regression.py
   ```

需要执行完整中制导链路时，显式授权检查器发起任务：

   ```bash
   python3 scripts/runtime_regression.py \
     --start-midcourse \
     --timeout 180 \
     --output runtime/results/guidance-001.json
   ```

   检查器默认不会发送控制命令。启用 `--start-midcourse` 后，它会等待任务进入 `running` 或
   `failed`，无论结果如何都会写出 JSON 报告。

## 算法迭代：外部构建并热替换动态库

若只修改 `midcourse_alg` 的实现、公共 ABI 头与 `onboard/plane` 都不变，可在独立算法开发机编译
`libmidcourse_alg.so`，目标机不再执行 Docker build。算法构建器固定为 Ubuntu 22.04，确保动态库与
`plane` 运行镜像的 glibc/libstdc++ 基线一致；目标机既不需要 `ubuntu:22.04` 构建基础镜像，也不需要
plane builder cache。它只需要已经导入运行所需的 `plane` OCI 镜像。

先在 `.56` 等完整构建机预制构建器并输出精简 SDK。SDK 只包含算法源码、权威 `common_include`、两个
构建脚本和构建器 OCI 归档，不包含 `onboard`、PX4、Gazebo 资产或目标机运行镜像：

```bash
cd /path/to/midcourse_lab
python3 scripts/prepare_algorithm_builder.py \
  --output /data/midcourse-algorithm-builder-ubuntu22.04.tar
python3 scripts/package_algorithm_sdk.py \
  --builder-archive /data/midcourse-algorithm-builder-ubuntu22.04.tar \
  --output /data/midcourse-algorithm-sdk
```

将整个 `midcourse-algorithm-sdk/` 从 `.56` 复制到外部算法开发机。外部开发机导入 OCI 归档后，只修改
SDK 内的算法源码并构建产物；构建容器禁用网络，且会运行算法 CTest：

```bash
cd /path/to/midcourse-algorithm-sdk
docker load --input images/midcourse-algorithm-builder-ubuntu22.04.tar
# 修改 sources/algorithm/midcourse_alg/ 后执行
python3 scripts/build_algorithm_artifact.py \
  --algorithm-dir sources/algorithm/midcourse_alg \
  --common-include sources/common/common_include \
  --output output/algorithm-update-001
```

将 `output/algorithm-update-001/` 整个目录传给已启动的目标机工作区。安装器会验证产物 SHA-256、
x86_64 ELF、实际 SONAME、公共 ABI 头哈希，并在当前 `plane` 镜像中执行离线 `ldd` 检查；通过后以
原子替换写入 `runtime/algorithm/`，只强制重建 `plane-uav1`：

```bash
cd /path/to/midcourse_lab
python3 scripts/install_algorithm_artifact.py \
  --artifact /path/to/algorithm-update-001
```

该操作会中断 `plane-uav1` 中正在运行的机载进程，不能视作进程内无缝加载。任务状态为 `preparing` 或
`running` 时安装器默认拒绝执行；必须先停止任务。`--force` 仅在操作者确认风险后允许跳过这一保护。
若新算法未通过后续验收，可回退到镜像内基线库：

```bash
python3 scripts/install_algorithm_artifact.py --remove
```

热替换要求 `algorithm/midcourse_alg.h` 与 `geo_types.h` 保持同一 ABI，且不修改 `sources/onboard`、三方
机载依赖或机载构建参数。任一条件不满足时，必须走上一节的 `build_dev_plane.py`，并在需要交付给纯部署
机时执行完整 `build_release.py`。目标机选用的 `plane` 镜像必须包含
`/opt/plane/algorithm-abi.ini`；该文件由当前 `services/flight/Dockerfile` 构建，旧镜像不能用于热替换。

## 完整重建与发布

以下变更不属于快速 `plane` 构建范围，必须使用 `build_release.py` 生成新的运行镜像：

- `sources/thirdparty/` 或 plane 镜像基础工具链变更；
- PX4、Gazebo assets、场景启动器或仿真服务变更；
- radar-bridge、control-api、console-web、Zenoh 服务变更；
- 需要交付到纯部署机的算法版本。

默认命令会完整重建六个服务。若本次只改动独立服务，且其余服务可继续使用当前已通过
`images/manifest.json` 校验的归档，可为这五个未改动服务重复指定
`--reuse-current-image SERVICE`。脚本会保留它们原有的镜像引用与归档，只构建未指定服务；生成的
清单仍会完整声明六份 OCI 归档。这样更新 control-api 等小服务时，目标机只需从构建机同步新增的
服务归档，不会重复传输 simulator 镜像。

完整构建完成后，使用新版本号执行：

```bash
python3 scripts/package_release.py
```

发布包位于 `dist/midcourse-lab-<version>/`。运行日志可通过
`python3 scripts/labctl.py logs` 查看；验收报告保存在 `runtime/results/`。
