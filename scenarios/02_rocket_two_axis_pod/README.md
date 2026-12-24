# 场景 02：火箭穿越机与两轴吊仓/艾晟D75/艾晟D65/HF-2603/中科D80/A2416A

在资产仓的 `geo_32_217857_119_105878` world 中启动火箭穿越机与顶部组合模型。`--aircraft-model` 选择 `rocket_two_axis_pod`（默认，两轴吊仓）、`rocket_aisheng_d75`（艾晟D75导引头）、`rocket_aisheng_d65`（艾晟D65导引头）、`rocket_hf_2603`（HF-2603单可见光两轴导引头）、`rocket_zhongke_d80`（中科D80）或 `rocket_jielian_a2416a`（A2416A捷联导引头）。所有飞机使用同一个 world，默认启动一架、不开启 Gazebo GUI，启动后保持待命，不自动解锁或飞行。

两轴吊仓、艾晟D75 与艾晟D65 组合模型总长均为 `590 mm`、质量 `5.00 kg`。每次启动从资产仓原生模型生成运行副本，继承质量、惯量、动力配置，以及装配生成器派生的重心参考、控制分配和 IMU/GPS 位置参数。

五个机型共用启动流程、运行目录 `${TMPDIR:-/tmp}/px4-scenarios/02_rocket_two_axis_pod` 和 Gazebo 分区 `px4_scenario_02_rocket_two_axis_pod`。启动前按本场景分区、运行目录、PX4 实例段（`0～n-1`）及端口预检冲突，不拦截宿主机上运行于独立分区与其他实例段的多槽位仿真（如 PX4 Ops 槽位 B，instance 10+）。使用无参数 `stop.sh` 按 PID 文件和本场景分区/运行目录定向停止当前场景，绝不误杀其他槽位进程。A2416A和中科的接口说明分别见[A2416A捷联导引头](#a2416a捷联导引头)和[中科D80](#中科d80)。

## 启动和停止

```bash
# 默认一架（rocket_two_axis_pod）
bash scenarios/02_rocket_two_axis_pod/start.sh

# 切换为火箭机 + 艾晟D75导引头组合模型
bash scenarios/02_rocket_two_axis_pod/start.sh --aircraft-model rocket_aisheng_d75

# 切换为火箭机 + 艾晟D65导引头组合模型（框架角偏航 ±110°、俯仰 -85°～+25°）
bash scenarios/02_rocket_two_axis_pod/start.sh --aircraft-model rocket_aisheng_d65

# 切换为火箭机 + HF-2603 单可见光两轴导引头（头朝上竖直安装，框架角 ±13°，500 m 真值跟踪）
bash scenarios/02_rocket_two_axis_pod/start.sh --aircraft-model rocket_hf_2603

# 两架中科D80，打开 Gazebo GUI
bash scenarios/02_rocket_two_axis_pod/start.sh --aircraft-model rocket_zhongke_d80 --gui -n 2

# A2416A捷联导引头，打开Gazebo GUI和靶机/雷达控制
bash scenarios/02_rocket_two_axis_pod/start.sh --aircraft-model rocket_jielian_a2416a --gui
# 可通过 --mount-pitch-deg（范围 [0,90]，0°水平朝前/+X，90°竖直朝上/+Z，默认 90°）指定捷联倾斜安装俯仰角：
bash scenarios/02_rocket_two_axis_pod/start.sh --aircraft-model rocket_jielian_a2416a --mount-pitch-deg 45
# 仅启动指定编号的飞机（逗号分隔，范围 1～10，与 -n/--count 互斥；例如仅启 2 号机，只占 instance=1 与 14581/14281/8002/9001）：
bash scenarios/02_rocket_two_axis_pod/start.sh --aircraft-model rocket_jielian_a2416a --aircraft-ids 2
bash scenarios/02_rocket_two_axis_pod/start.sh --aircraft-model rocket_jielian_a2416a --aircraft-ids 2,4

# 两轴吊仓或艾晟显式切换为 CSRT 图像跟踪
bash scenarios/02_rocket_two_axis_pod/start.sh --tracking-backend csrt

# 四架，打开 Gazebo GUI
bash scenarios/02_rocket_two_axis_pod/start.sh -n 4 --gui

# 使用已有本地资产，跳过远程版本检查
bash scenarios/02_rocket_two_axis_pod/start.sh --offline --gui -n 2

# 启用 A_fly5 悬停抖动配置；省略该选项或指定 off 使用原生行为
bash scenarios/02_rocket_two_axis_pod/start.sh --flight-vibration afly5 --gui

# 设置 10 m/s、向东（ENU +X）的恒定风
bash scenarios/02_rocket_two_axis_pod/start.sh \
  --wind-speed 10 --wind-direction 0

# 需要恢复飞机之间的刚体碰撞和互相致损时显式启用
bash scenarios/02_rocket_two_axis_pod/start.sh -n 2 --enable-collision

# QGC 在远程机器时，显式指定 QGC 的 UDP 地址
bash scenarios/02_rocket_two_axis_pod/start.sh --gui \
  --target-qgc-address 192.168.1.100:14550

# 打印给局域网客户端使用的指定地址
bash scenarios/02_rocket_two_axis_pod/start.sh -n 2 \
  --advertise-host 192.168.1.56

bash scenarios/02_rocket_two_axis_pod/stop.sh
```

`-n` 支持 1～10，默认为 1。飞机在 world 中按 5 米间隔排列，首机平面位置为 ENU `(5.25,5) m`，后续飞机从该偏移按网格展开；格点避开当前地形三角面的对角共边，使尾底位于单一平面内。`--aircraft-model` 默认 `rocket_two_axis_pod`，可选 `rocket_aisheng_d75`、`rocket_aisheng_d65`、`rocket_zhongke_d80` 或 `rocket_jielian_a2416a`；五个机型使用相同的 world、PX4 飞行接口和 `/uav_<id>/pod` 话题前缀，但各自使用独立的生成器、控制器、网关和地面站。

### Simulink 正式入口开关

`start.sh` 和 `stop.sh` 均使用无值开关 `--simulink`：添加时启用 CJ 模式，省略时沿用原有流程。开关最多指定一次，不接受参数值或等号赋值。

首次拉取 `simulink-sim` 分支后，由于编译产物（`_local/`、`build/`、`.so`）不随仓库提交，启动前需在本地执行一次完整编译（要求本仓库与同级 `../px4-gazebo-assets` 均位于 `simulink-sim` 分支）：

```bash
# 1. 核对 PX4 与相邻 ../px4-gazebo-assets 均处于 simulink-sim 分支
python3 -B Tools/simulation/simulink_cj/check_workspace.py

# 2. 编译 PX4 SITL 与载荷桥接模块（生成 build/px4_sitl_default/bin/px4 等）
make px4_sitl_default

# 3. 编译 CJ 生产动力学动态库（生成 Tools/simulation/simulink_cj/runtime/_local/build/libcj_plant.so）
cmake -S Tools/simulation/simulink_cj/runtime -B Tools/simulation/simulink_cj/runtime/_local/build -DCMAKE_BUILD_TYPE=Release
cmake --build Tools/simulation/simulink_cj/runtime/_local/build -j4

# 4. 自动下载校验私有开发头并编译 Gazebo 运动学后端与驱动（生成 Tools/simulation/simulink_cj/kinematic/_local/build/lib/libcj-*.so）
python3 -B Tools/simulation/simulink_cj/kinematic/build.py --jobs 4
```

编译完成后即可启动或定向停止：

```bash
# 原有仿真启动流程
bash scenarios/02_rocket_two_axis_pod/start.sh

# 正式 CJ 启动：需兼容的统一环境模型 ABI2 和私有 Gazebo 库
bash scenarios/02_rocket_two_axis_pod/start.sh --simulink

# 双机 GUI 示例（可选 rocket_two_axis_pod / rocket_aisheng_d75 / rocket_aisheng_d65 / rocket_zhongke_d80 / rocket_jielian_a2416a）
bash scenarios/02_rocket_two_axis_pod/start.sh --simulink -n 2 --gui --aircraft-model rocket_two_axis_pod

# 正式 CJ 定向停止：只处理已登记的本次进程，保留日志
bash scenarios/02_rocket_two_axis_pod/stop.sh --simulink
```

CJ 模式使用独立运行目录、逐机 CJ 进程和 UDP/HIL；Gazebo 供给风、地形、重力及大气真值，CJ 计算机身动力学，Gazebo 保留吊舱与相机。启动先检查新模型 ABI2，缺失或不匹配时在创建目录或启动进程前报错，不自动回退。运行 world 和 ROMFS 仅修改本次副本；已有正式场景运行时拒绝冲突启动。统一模型导出与隔离场景单机正常起降已通过，正式完整业务场景仍待联合验收；构建、配置与证据见 runtime 说明。

CJ 协调器常驻前台监督子进程；显示“CJ独立协调进程运行中”后，终端保持占用。各服务的标准输出和错误输出写入本次 `run/logs/<服务名>.log`；终端显示接口信息与协调状态。

**无参数 `stop.sh` 执行本场景分区定向停止**：只停止归属 `${TMPDIR:-/tmp}/px4-scenarios/02_rocket_two_axis_pod` 或 `GZ_PARTITION=px4_scenario_02_rocket_two_axis_pod` 的 PX4 SITL、Gazebo 及吊舱场景进程，既不误杀其他独立槽位（如 PX4 Ops 槽位 B），也不替代 `stop.sh --simulink` 的 CJ 登记式定向停止。独立运动学验证的进程管理仍由其自身入口负责；正式入口的当前边界见 [runtime/README.txt](../../Tools/simulation/simulink_cj/runtime/README.txt)。

吊仓/导引头单目标跟踪默认使用 `sim_truth`，用于优先验证后续导引算法；两轴吊仓或艾晟只有显式指定 `--tracking-backend csrt` 才使用 CSRT 图像跟踪；中科和A2416A仅支持 `sim_truth`，指定 `csrt` 会在启动前报错。`sim_truth` 的自动锁定从视野中选择最靠近画面中心的飞机，手动框选只在选框内的飞机中选择；锁定后绑定该 Gazebo 实体，不因多目标交叉而自动换锁。可锁定候选包含本场景全部所选机型的 `<aircraft-model>_<id>` 普通飞机，以及运行时动态出现的 `xiaomotuo` 和 `xiaobianfu`，不将地形或标志物当作候选。

每机出生绝对 Z 取对应静态地形碰撞三角面的插值高度，加该机生成目录 `parameters.json` 中 `simulation.spawn_pose` 的 Z（当前0.215 m）；`prepare_world.py --altitude` 可显式覆盖这一竖直相对高度。初始yaw为0，roll/pitch将机体+Z对齐该三角面的向上单位法线，吊仓相对机体的安装保持继承，实体随后按正常刚体物理演化。当前双机默认坐标约为 `(5.25,5,-0.036526112) m`、`(10.25,5,-0.268718752) m`，初始RPY约为 `(−0.0884°,2.6588°,0°)`；对应地面高度为−0.251526112 m、−0.483718752 m，圆柱尾底到当地地面的最小法向间隙约4.77 mm。

地形采用当前world的米制Z_UP、平移tile、单平铺实例DAE三角面，缺失、不支持或格点未被地形覆盖时启动报错；世界中心雷达保持在 `(0,0)`，出生点和镜头不会位于雷达杆内部。`GZ_IP=127.0.0.1` 只限制 Gazebo Transport 使用回环接口，不影响 MAVLink、吊仓 UDP 和 RTSP 的局域网访问。

### 恒定风场

`--wind-speed MPS` 设置恒定风速，单位为 `m/s`，默认 `0`，允许范围为 `0～100`；`0` 表示关闭风场。`--wind-direction DEG` 设置 Gazebo world ENU 坐标系中的水平空气流向角，默认 `0°`，允许范围为 `[0,360)`。该角度表示风“吹向哪里”，不是气象学中风“从哪里来”的来向角：`0°` 向东（`+X`）、`90°` 向北（`+Y`）、`180°` 向西（`-X`）、`270°` 向南（`-Y`）。任意角度对应的 world 风速向量为 `(speed*cos(direction), speed*sin(direction), 0)`；即使在零风速时指定方向也允许，但不会产生物理作用。

省略 `--simulink` 时，风场通过四种普通组合火箭机已经继承的 `AdvancedLiftDrag` 气动插件改变相对空速；不加载 `WindEffects` 的按质量近似外力，也不影响由场景插件直接设置位姿的靶机、固定雷达或静态场景。当前火箭机只配置了单个简化气动平面，没有独立尾翼气动力、完整三维失速模型或风洞辨识，因此该功能用于场景级抗风和控制链路验证，不能解释为真实火箭机的完整风场性能。

### 可选悬停抖动

`--flight-vibration off|afly5` 默认 `off`。关闭时沿用原来的机体、IMU、世界物理步长和 PX4 参数，不加载或构建抖动插件。`afly5` 使用基础火箭模型的 `config/flight_hover.json`，只对当前运行 world 内全部普通飞机启用，不影响靶机或源资产；支持四个组合机型及多机。

开启后，基础模型插件在离地且旋翼达到运行转速时逐渐加入低频机体外力/外力矩和随旋翼转速变化的 IMU 局部谐波，分别表示整机摆动与安装处的振动。世界物理最大步长缩小至 `0.001 s`，IMU 更新率按配置提高至 `1000 Hz`，相机、吊舱关节、网络端口、碰撞开关及跟踪配置保持原有接口。更高更新率会增加仿真负载，多机或完整地图下实时率可能降低。

该配置是 `A_fly5.ulg` 悬停工况的经验扰动，不代表完整机架柔性或已辨识的高速动力学。开关不改写 PX4 控制增益；启用时只在运行副本机体文件末尾设置 `IMU_GYRO_CUTOFF=25 Hz` 和 `IMU_DGYRO_CUTOFF=20 Hz`，与日志滤波条件对齐，不自动解锁或起飞。姿态运动与 IMU 波动应分别验收，不能把 IMU 局部加速度当成整机运动。参数定义及适用边界见资产仓基础火箭模型的抖动说明。

运行目录中的 `flight_vibration.json` 保存启用的配置值、SHA256、物理步长和每架飞机的 IMU 输入/输出话题，便于与日志对照；未启用时不保留该文件。仿真记录仍位于各 PX4 实例运行目录。关闭该选项后重新启动即可恢复原生行为。

离线回归检查（不启动仿真）：

```bash
python3 -m unittest discover -s scenarios/02_rocket_two_axis_pod -p test_flight_vibration_scene.py -v
python3 -m unittest discover -s scenarios/02_rocket_two_axis_pod -p test_zhongke_launcher.py -v
```

### WSL 图形环境

WSL 下启动脚本默认设置 `GALLIUM_DRIVER=d3d12` 和
`MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`，使 Gazebo GUI 与无窗口相机使用
NVIDIA GPU；已显式设置的环境变量优先。可用 `glxinfo -B` 检查渲染器，
应显示 `D3D12 (NVIDIA ...)` 和 `Accelerated: yes`；`llvmpipe` 表示 CPU 软件渲染。

中文界面和 SVG 图标需要安装字体与 Qt 组件：

```bash
sudo apt-get install fonts-noto-cjk libqt5svg5 mesa-utils
sudo usermod -aG render,video "$USER"
```

加入设备访问组后，重新登录终端再启动场景。字体安装后需重新打开 GUI。

未指定 `--advertise-host` 时，脚本读取系统主默认路由接口上的全局 IPv4；它不会使用 mihomo 等代理策略路由的 `198.18.0.0/15` 地址。若机器有多条默认路由，可显式传入 `--advertise-host 192.168.1.56`。

## 资产仓

资产仓默认位于 PX4 仓库同级的 `../px4-gazebo-assets`。默认在线模式下，资产仓不存在时自动下载：

```text
https://github.com/desneo/px4-gazebo-assets.git
```

`start.sh` 默认在资产仓处于 `main` 分支时，每次启动获取远程 `origin/main`，并确认本地 `main` 已包含远程最新提交。本地提交与远程相同或领先时均可启动；远程检查失败，或本地提交落后/分叉于 `origin/main` 时，脚本会报告原因并停止。若资产仓当前不在 `main` 分支（含分离头指针），则直接使用当前分支并跳过 `origin/main` 远程版本检查。

显式添加 `--offline` 时，只使用已有本地资产仓，不下载资产、不获取远程提交，也不比较本地提交与 `origin/main`，因此无法确认资产是否为远程最新版本。所有模式均允许任意分支以及工作区存在未提交修改；脚本直接使用当前工作区生成运行模型，不会执行 `reset`、`checkout` 或覆盖本地修改。离线模式仍会检查所需文件和运行依赖，并按需增量构建。

可用环境变量覆盖位置和首次下载地址；已有资产仓的远程检查使用其 `origin`，不受 `PX4_GAZEBO_ASSETS_URL` 影响：

```bash
PX4_GAZEBO_ASSETS_ROOT=/path/to/px4-gazebo-assets \
PX4_GAZEBO_ASSETS_URL=https://example/model-repo.git \
  bash scenarios/02_rocket_two_axis_pod/start.sh
```

已有资产仓使用代理地址且拉取失败时，可将 `origin` 的拉取地址设为 GitHub 官方地址：

```bash
git -C ../px4-gazebo-assets remote set-url origin https://github.com/desneo/px4-gazebo-assets.git
```

脚本会增量构建 PX4 SITL、所选机型的吊仓/导引头插件及本场景的碰撞监控和靶机航迹插件，默认启动靶机 command 服务；使用 `--gui` 时也会增量构建 world 的地图中心 GUI 插件，并启动雷达管理服务。

## 吊仓姿态与定位

吊仓沿用新CAD原始零位，镜头朝机体 +Z；外轴 yaw 绕水平 +X、范围±60°，内轴 pitch 绕随动 −Y、范围−80°～+30°，运动链为 `Rx(yaw) Ry(-pitch)`，协议 v7、`motion_head_joint_right_positive`。外轴穿过球心，球心不随外轴公转。机械 yaw 不是绕竖直轴的水平 pan；机体倾转后，两轴和可达域随机体变化。

水平安装时，yaw=0、pitch=−80°的前向光轴仍高于水平约10°。默认2 km来源距离、world中心海拔加100 m的靶机，其初始仰角约3°；近距、更高目标或载机倾转时，应依据实际机械可达域和罩壳遮挡检查图像覆盖。雷达检出不表示该方向已能由吊仓镜头锁定；当前入口不承诺任意方向跟踪。

定位箭头的Z随该机地形插值后的出生绝对Z设置。每架飞机西侧设置橙黄色、无碰撞的 `POD_LOCATION_MARKER_i` 定位箭头，箭头约在该机出生原点Z上方0.35 m处，指向顶部吊仓附近。可在实体树搜索 `rocket_two_axis_pod_i` 或 `POD_LOCATION_MARKER_i`，再使用“飞机定位与跟随”抵近。浏览相机近裁剪距离为0.005 m；近景缩放时将鼠标指向实体表面，避免以远处背景作为缩放参考，右键缓慢拖动微调。浏览相机和吊仓视频相机分别配置。厘米级部件可先将浏览相机灵敏度设为0.1，再按场景尺度调整；该服务同时影响缩放、平移和旋转，需在GUI服务就绪后、同一Gazebo分区执行，每次重启GUI后重新设置：

```bash
GZ_PARTITION=px4_scenario_02_rocket_two_axis_pod GZ_IP=127.0.0.1 \
  gz service -s /gui/camera/view_control/sensitivity \
  --reqtype gz.msgs.Double --reptype gz.msgs.Boolean \
  --timeout 3000 --req 'data: 0.1'
```

## 雷达

world 中心固定放置一套无碰撞体的雷达外观，天线相位中心距当地地面 `3 m`。雷达实体始终存在，但默认不扫描；使用 `--gui` 启动后，在地图右侧“雷达控制”面板中手动启动或停止。启动脚本不提供自动开启雷达的命令行参数。

“飞机定位与跟随”“雷达控制”和“靶机控制”位于同一个固定在 3D 地图右侧的纵向容器中，不能拖动、最小化或关闭，各自只保留折叠按钮。容器顶部预留独立安全区放置“回到地图中心”按钮，控制卡片从按钮下方开始排列，不再遮挡按钮；折叠后标题仍停留在右侧，内容超过窗口高度时在容器内滚动。

“飞机定位与跟随”列表包含本场景全部普通 PX4 飞机，并在靶机运行期间动态加入当前靶机。选择一架飞机后，Gazebo 视野立即定位到该模型并持续跟随移动，不改变飞机航迹、PX4 模式或控制状态。跟随过程中向前滚动鼠标抵近目标、向后滚动远离目标，最小跟随距离为 `0.25 m`；按住中键拖动可绕机旋转观察角度。距离和方位直接作为相对飞机的跟随偏移实时更新，调整期间不会解除跟随，因此飞行中的飞机始终保持为观察中心。为避免地面视角进入地下，环绕俯仰角最低限制为飞机中心上方约 `2°`。点击“停止跟随”恢复自由视角；点击“回到地图中心”同样会先退出跟随，再回到 world 中心点上方200米的俯视视角。靶机终止或被清理时，如果视野正在跟随该靶机，会自动退出跟随。

雷达按航迹级传感器建模，不使用目标的精确位置直接冒充输出。它具有以下特性：

- 360° 方位覆盖，俯仰覆盖 `-5°～60°`，最小作用距离 `50 m`；
- 航迹频率默认 `1 Hz`，可在界面修改为 `1.0～2.0 Hz`，支持 `1.5 Hz` 等小数；非法值会阻止启动，运行期间频率锁定；
- 仅探测“小摩托”和“小蝙蝠”及其第2～4架编队靶机，标称稳定探测距离为 `5 km`；
- 标称距离内、满足视线和俯仰条件时稳定检出；标称距离外10%的过渡区按距离衰减，之后不检出；
- 使用资产地形瓦片高度近似低空地形遮挡，并叠加随距离增大的距离/角度误差、径向速度误差以及 `120～200 ms` 的处理延迟抖动；
- 连续两帧命中后确认航迹，短时丢失最多保持三帧；随机种子固定，便于重复验证；默认不生成虚警；
- 雷达过滤全部己方 PX4 飞机，包括 `rocket_two_axis_pod_*`、`rocket_aisheng_d75_*`、`rocket_aisheng_d65_*`、`rocket_zhongke_d80_*` 和 `rocket_jielian_a2416a_*`，不为它们建立或发送航迹。靶机输出只有稳定 `track_id` 和统一目标类别，不包含 Gazebo 模型名、飞机编号或敌我属性。

雷达航迹频率输入框下面会显示 `1.0～2.0 Hz` 范围。点击“停止雷达”后立即停止扫描和 UDP 输出，但 world 中的雷达外观保留。

雷达航迹发送到“地面站地址（雷达航迹）”输入框指定的 UDP 地址。本地修改会持久保存，下次启动 GUI 时自动恢复；雷达停止时可以修改，运行或正在启停时锁定。雷达每次扫描发送一个包含零条或多条航迹的数据报，例如：

```json
{"type":"radar_tracks","source":"radar_center","schema_version":1,"timestamp_ms":1792108800000,"scan_sequence":12,"scan_rate_hz":1.0,"radar":{"latitude":32.21785738,"longitude":119.10587784,"altitude_msl_m":7.02},"tracks":[{"track_id":3,"state":"confirmed","classification":"small_target","confidence":0.99,"range_m":1996.8,"azimuth_deg":0.12,"elevation_deg":2.7,"radial_speed_m_s":-34.6,"latitude":32.21789,"longitude":119.12708,"altitude_msl_m":101.5}]}
```

经纬高、距离和速度均为带误差的雷达量测，不是真值。`altitude_msl_m` 使用 MSL 米，`radial_speed_m_s` 以远离雷达为正。雷达关闭时，靶机航迹和 QGC 虚拟 MAVLink 代理仍可独立运行。

## 靶机控制

所有启动方式默认加载靶机航迹插件并启动靶机 command 服务，等待指令，不自动生成靶机。使用 `--gui` 启动时，Gazebo 界面右侧显示“靶机控制”面板。面板可以选择小摩托或小蝙蝠、`1～4` 架数量、运动轨迹及对应参数，并统一启动或终止全部靶机。雷达管理服务随 `--gui` 启用。

靶机使用资产仓模型的视觉部分，由 Gazebo 场景航迹插件按仿真时间直接控制位姿；它不启动独立 PX4、不运行传感器或气动插件，也不占用普通飞机的 MAVLink 端口。第1架保留模型名 `xiaomotuo` 或 `xiaobianfu`，后续成员依次使用 `_2`～`_4` 后缀。重复点击启动会提示先终止当前编队；点击“终止全部靶机”会从 world 删除全部成员，并立即停止航迹和 QGC 状态发送。普通火箭机和吊仓仍使用真实 PX4 SITL，不受影响。

小摩托和小蝙蝠均以机体 `+X` 为机头。航迹插件从实际轨迹切线同时计算位移和机头朝向，圆形和正弦运动期间会持续改变朝向；终点等待时保留最后飞行朝向。Gazebo 暂停时全部靶机停止推进，恢复后从原仿真时间继续。

靶机与 PX4 飞机发生碰撞判定后，管理服务会立即停止该靶机的 QGC/MAVLink 状态推送，并根据当前运动状态与所在瓦片地形高程计算落点地面高度，通知航迹插件进入轻量化 6DoF 运动学失控坠毁（保留部分水平惯性、叠加重力与二次空气阻力减速并三轴翻滚俯冲，不添加粒子特效，且坠落期间不再二次触发碰撞事件）。靶机落至实际地面高度时立即（0 秒）从 Gazebo 中移除视觉模型：多靶编队中其余未受损靶机继续飞行，雷达在坠落阶段持续跟踪掉高并于移除后按既有规则滑行 3 个扫描周期消批；单靶或全部靶机均已坠毁移除后，会话自动清理并回到 `idle`，可直接启动下一轮靶机。

运动轨迹中，机型切换时自动设置经过模型飞行验证的默认巡航速度，并在界面显示有效范围：

- 小摩托：默认 `35 m/s`，允许 `25～65 m/s`；
- 小蝙蝠：默认 `10 m/s`，允许 `10～30 m/s`。

速度、距离或其他参数无效时，界面和后端都会提示原因并阻止整组启动。来源距离是距 world 中心的水平距离，允许 `100～10000 m`，默认 `2000 m`。海拔高度使用 MSL，默认值是 world 中心海拔加100米，即当前 world 约 `104.02 m`。后端按每个成员的实际轨迹和高度差检查地形覆盖，运动轨迹的所有成员都必须高于各自整段航线最高地形至少30米；定点悬停只检查每个成员所在点的地形覆盖与30米净空。

起始位置通过相对 world 中心的**起始方位角（`0～360°`，正北 `0°`、顺时针正东 `90°`，默认 `90°`）**与**来源距离**确定；非悬停轨迹还可设置**掠过中心侧（`左侧` / `右侧`，按靶机来袭/飞行方向判左右）**和**偏离中心距离 `d`（`0 ≤ d < 起始距离`，默认 `0 m` 直穿中心）**，使航线以最近垂直距离 `d` 从备战中心旁侧飞过。GUI 提供四种轨迹：

- 直线飞行：从来源点按设定的中心偏离航向飞向中心旁侧并一直推进到当前场景地形边界，在边界终点保持静止（多机编队按最先触及场景边界的成员整组停止，确保全部成员不越界）；
- 圆形盘旋：以配置半径持续盘旋，可选择顺时针或逆时针（初始切向航向同样遵循上述方位角与偏离中心设置）；
- 正弦摆动：从来源点沿上述偏离中心直线主轴向场景边界推进，按配置振幅和波长横向摆动（自动按振幅与编队偏移内缩终点以避免越界），到达边界终点后保持静止；
- 定点悬停：直接在指定悬停方位角、水平距离和海拔生成靶机，机头朝向中心，持续保持位置和朝向，直到终止或碰撞。面板隐藏速度与偏离中心输入，切回运动轨迹后保留原巡航速度。

盘旋半径允许 `10～5000 m`。正弦振幅允许 `1～2000 m`，波长允许 `20～10000 m`。

数量大于1时使用固定编队。第1架是基准机，第 `i` 架的横向偏移和高度偏移分别为 `(i-1) × 横向间距` 与 `(i-1) × 高度差`。横向偏移始终相对基准轨迹的实时切线方向计算，因此转弯和正弦摆动时仍保持设定间距。横向间距允许 `1～1000 m`，高度差允许 `-1000～1000 m`；圆形编队的总横向偏移必须小于盘旋半径。该功能直接控制场景视觉模型，不模拟靶机自身的起飞、气动或飞控故障。

定点悬停同样支持 `1～4` 架。指定距离对应第1架，其他成员以第1架朝向为基准应用固定横向间距及高度差，机头保持平行；各成员到中心的距离可能不同。这是视觉靶机的固定世界位姿，不运行 PX4 悬停控制。

靶机 command 服务和雷达功能需要系统 Python 能导入 `gz.transport13` 和 `gz.msgs10`，不需要 `pymavlink`。靶机位姿按每个仿真步更新，管理服务以20 Hz接收位置状态。靶机不发送独立 UDP 真值数据。

每架靶机同时通过轻量 MAVLink 代理出现在 QGroundControl 中。默认发送到 `127.0.0.1:14550`，第1架使用 `SYSID=200`，其余成员依次使用连续 SYSID；可通过 `--target-qgc-address HOST:PORT` 和 `--target-sysid ID` 修改起始值，起始值范围为 `1～251`。代理只发送 `HEARTBEAT`、`ATTITUDE`、`GLOBAL_POSITION_INT`、`GPS_RAW_INT` 和 `VFR_HUD`，不监听或执行 QGC 控制指令，也不占用普通飞机的 `14580+i` 端口。`ATTITUDE` 与位置消息均为5 Hz，姿态使用轨迹实时切线转换得到的 NED yaw。启动脚本会拒绝与普通飞机 `SYSID 1～n` 重叠的起始 SYSID。某架靶机碰撞后立即停止其 QGC 遥测并转入失控坠毁、触地即刻移除，其余成员继续运行；终止编队后全部代理立即停止发送。

### Agent command 定点悬停

在与场景相同的 `GZ_PARTITION=px4_scenario_02_rocket_two_axis_pod`、`GZ_IP=127.0.0.1` 环境下，向 `/scenario/02/target/command` 发布 `gz.msgs.StringMsg`，`data` 为以下 JSON，即可在中心东侧500米、海拔120米处生成一架静止小摩托（所在点须满足地形净空要求）：

```json
{
  "command": "start",
  "model": "xiaomotuo",
  "trajectory": "stationary",
  "count": 1,
  "distance": 500,
  "azimuth_deg": 90,
  "altitude": 120,
  "speed": 0
}
```

`speed` 可以省略或为 `0`，其他值无效；`count` 省略时为1。`azimuth_deg` 取值 `0～360°`（正北 `0°`、正东 `90°`，兼容旧字段 `direction`: `east_west` / `northeast_45`）。多架时同时提供 `lateral_spacing` 和 `altitude_step`，编队校验与面板一致。运行中重复启动会被拒绝，需先发送 `{"command":"stop"}`。

悬停期间状态为 `running`，说明为“正在定点悬停”，QGC 持续收到固定位置、固定朝向和零速度。航迹 `POSE` 状态持续返回 `speed=0、done=false`；碰撞后立即停止该成员 QGC 遥测并进入失控坠毁、触地即刻移除，停止命令清理全部模型。

### Agent command 控制示例

agent 在与场景相同的 `GZ_PARTITION=px4_scenario_02_rocket_two_axis_pod`、`GZ_IP=127.0.0.1` 环境下，向 `/scenario/02/target/command` 发布 `gz.msgs.StringMsg`（`data` 为 JSON），支持 `line`（直线飞行）、`circle`（圆形盘旋）、`sine`（正弦摆动）和 `stationary`（定点悬停）。非悬停轨迹可选提供 `pass_side`（`"left"` / `"right"`，默认 `"left"`）和 `pass_offset_m`（`0 ≤ d < distance`，默认 `0`）。已移除原 `mode: "continuous"` / `trajectory: "continuous"` 连续直飞模式；运行中重复启动会被拒绝，需先发送 `{"command":"stop"}` 回到 `idle`。

订阅 `/scenario/02/target/status` 等待 `starting`、`stopping`、`running`、`collided`、`idle` 或 `error`。单靶状态继续提供 `model`；编队状态另外提供 `target_models` 和逐成员 `targets`，其中包含 `target_id`、`entity_name` 和 `state`。请求被拒绝时，状态中的 `error` 字段说明原因。QGC 发送或编码异常只报告状态并持续重试，不终止航迹。下面的 Python 示例等待 command 连接及每条命令的执行结果，可嵌入 agent：

```bash
export GZ_PARTITION=px4_scenario_02_rocket_two_axis_pod
export GZ_IP=127.0.0.1
```

```python
import json
import queue
import time
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node

node = Node()
statuses = queue.Queue()
def on_status(message):
    statuses.put(json.loads(message.data))

assert node.subscribe(StringMsg, "/scenario/02/target/status", on_status)
publisher = node.advertise("/scenario/02/target/command", StringMsg)
deadline = time.monotonic() + 5
while not publisher.has_connections():
    if time.monotonic() >= deadline:
        raise TimeoutError("靶机 command 服务未连接，请检查场景和 GZ_PARTITION")
    time.sleep(0.05)

def command(payload, expected):
    while not statuses.empty():
        statuses.get_nowait()
    if not publisher.publish(StringMsg(data=json.dumps(payload))):
        raise RuntimeError("发送靶机命令失败")
    deadline = time.monotonic() + 30
    while True:
        try:
            status = statuses.get(timeout=max(0.01, deadline - time.monotonic()))
        except queue.Empty as error:
            raise TimeoutError("等待靶机状态超时") from error
        if status.get("error") or status["state"] == "error":
            raise RuntimeError(status["message"])
        if status["state"] == expected:
            return status
        if time.monotonic() >= deadline:
            raise TimeoutError("等待靶机状态超时")

command({
    "command": "start", "model": "xiaomotuo", "count": 1,
    "trajectory": "line", "speed": 35, "altitude": 104.02,
    "distance": 2000, "azimuth_deg": 60,
    "pass_side": "left", "pass_offset_m": 500,
}, "running")
# 回合结束或准备下一轮前，先停止当前靶机：
# command({"command": "stop"}, "idle")
```

## 碰撞致损

场景默认关闭飞机之间的刚体接触和互相致损，避免两架飞机相遇后因接触约束物理耦合。每架飞机的所有碰撞体使用独立的 SDFormat `category_bitmask` / `collide_bitmask`；地形和建筑物保留默认位掩码，所以飞机与环境的原生碰撞不受影响。使用 `start.sh --enable-collision` 可启用飞机之间的原生刚体碰撞和互相致损。

飞机与地形、建筑物、靶机仍采用确定性的 `damage-on-contact`。致损服务直接调用对应 SITL 实例的 PX4 内置故障注入命令，将全部电机设为关闭；它不占用 MAVSDK UDP 端口，也不会改变外部控制程序的连接。

- PX4 与 PX4：默认不产生刚体接触，也不关闭电机；使用 `--enable-collision` 时恢复 Gazebo 原生接触检测，发生接触后两架飞机都关闭全部电机。
- PX4 与地面或建筑物：使用 Gazebo 原生碰撞检测；飞机确认离地1米后才启用该规则，避免出生点的地面接触触发故障。明确处于 `AUTO_LAND`、`AUTO_PRECLAND`，或处于 `AUTO_RTL` 且当前有效位置设定点为 `LAND` 时，正常降落触地被豁免。RTL 的爬升、返航和盘旋阶段不豁免，其他飞行中表面接触仍关闭全部电机。降落豁免不适用于已显式启用的飞机间接触或飞机与靶机的接触。
- PX4 与靶机：靶机继续采用轻量场景航迹，不参与刚体碰撞。**碰撞即损毁，不设置相对速度门槛，包括零相对速度接触。** 监控器从运行中的 PX4 模型读取各物理碰撞体的尺寸、中心和实时姿态，逐个与靶机的简化定向包围盒检查相交；支持俯仰、横滚、偏航和吊仓关节运动，不使用固定整机尺寸。圆柱、球等形状使用局部外接盒近似。当前9个CAD网格碰撞体的实际DAE顶点、实例节点变换、米制单位与mesh缩放在生成世界时读取，分别保存局部包围盒中心和半尺寸；运行时将局部中心经该collision的实时世界姿态变换，随载机和活动关节运动。物理mesh和原生接触传感器完整保留，不以这些检测盒替换。检测盒包含网格空腔及盒角，因此靶机交会判定仍是保守近似。相对速度 `|V_px4 - V_target|` 仅用于记录事件。

mesh检测配置以实际 `model/link/collision` 唯一键绑定。当前支持资产仓导出的具备有效法线的Z_UP、三角面、平铺实例节点DAE，以及节点平移、旋转、缩放和仿射矩阵；支持非单位mesh缩放与非零局部中心。缺失、空、非有限或退化网格、未知格式、其他up_axis、嵌套节点、submesh选择或重置中心等情况在生成世界前明确拒绝。插件配置缺失或重复同样报错，不静默忽略碰撞体。

PX4 与靶机碰撞后，PX4 关闭全部电机，靶机冻结在碰撞位置，状态变为“已碰撞”，立即停止航迹和虚拟 MAVLink 遥测，但不模拟自由落体。模型保留在 world 中，点击“终止靶机”后才清理。雷达若仍在运行，会按自身的航迹保持/丢失规则处理该目标。

当前地理 world 的地面和高程结构统一包含在 `tile_*::terrain::ground` 网格碰撞体中，因此事件中不区分“地面”和“建筑物”，两者执行相同致损策略。重复接触不会重复注入故障。

所有碰撞事件写入：

```text
/tmp/px4-scenarios/02_rocket_two_axis_pod/logs/collision-events.jsonl
```

每行是一个 JSON 对象，包含碰撞类型、仿真时间、飞机编号、相对速度、ENU/WGS84 位置、是否触发致损以及各 PX4 实例的故障注入结果。致损事件记录 `reason=collision_damage_policy`，直接降落豁免记录 `reason=normal_landing_mode`，RTL 最后降落阶段记录 `reason=rtl_landing_setpoint` 和当前设定点的有效标记、类型；关闭机间碰撞时收到的防御性 `px4_px4` 事件记录 `reason=aircraft_collision_disabled` 且不注入故障。

## 多机接口

第 `i` 架飞机使用：

- PX4/MAVSDK UDP：`14580 + i - 1`；
- PX4 导引头遥测 UDP：`9000 + i - 1`；两轴接收 JSON，艾晟、捷联和中科接收原始二进制帧；
- 厂家地面站 JSON 默认外发 UDP：`9100 + i - 1`，场景不启动该端口的接收端；
- `rocket_two_axis_pod`：指令/遥测 UDP `8770 + i - 1`，共享 RTSP 端口 `8554`，视频路径 `/two_axis_pod_i`；
- `rocket_aisheng_d75`：指令/遥测共用 TCP `8001 + i - 1`（网关作为服务端监听，客户端主动建连即推送遥测，与真实导引头一致），共享 RTSP 端口 `8554`，视频地址 `rtsp://主机:8554/aisheng_d75_i`（广角/长焦共用）；
- `rocket_aisheng_d65`：与 `rocket_aisheng_d75` 模型、插件、网关及地面站完全解耦（独立 `aisheng_d65::GimbalController`、框架角偏航 `±110°` / 俯仰 `-85°～+25°`），指令/遥测共用 TCP `8001 + i - 1`，共享 RTSP 端口 `8554`，视频地址 `rtsp://主机:8554/aisheng_d65_i`（广角/长焦共用）；
- `rocket_hf_2603`：完全解耦的头朝上竖直安装单可见光两轴导引头（`hf_2603::GimbalController`、框架角 `±13°`、500 m 作用距离门限），指令/遥测共用 TCP `8001 + i - 1`（32 字节帧头 `0x55 0xAA 0x55`，50 Hz 推流），PX4 侧由独立模块 `hf2603_udp_bridge` 监听 UDP `9000 + i - 1` 并发布 `dyt_hf2603_telemetry`，地面站另支持原生 JSON 外发 `9100 + i - 1`，共享 RTSP 端口 `8554`，视频地址 `rtsp://主机:8554/hf_2603_i`；
- `rocket_zhongke_d80`：指令/遥测共用 UDP `8880 + i - 1`，共享 RTSP 端口 `8554`，视频地址 `rtsp://主机:8554/zhongke_d80_i`；
- `rocket_jielian_a2416a`：指令/遥测共用 TCP `8001 + i - 1`（导引头侧监听，客户端主动连接），104字节原始遥测帧发送到飞控 UDP `9000 + i - 1`，共享 RTSP 端口 `8554`，H.264 RTSP `rtsp://主机:8554/jielian_a2416a_i`；
- Gazebo 话题：`/uav_i/pod/*`。

例如两架飞机：

```text
飞机1：udp://192.168.1.56:8770
       两轴JSON udp://192.168.1.56:9000
       rtsp://192.168.1.56:8554/two_axis_pod_1
飞机2：udp://192.168.1.56:8771
       两轴JSON udp://192.168.1.56:9001
       rtsp://192.168.1.56:8554/two_axis_pod_2
```

`--aircraft-model rocket_aisheng_d75` 时（`rocket_aisheng_d65` 端口相同，RTSP 路径为 `/aisheng_d65_i`）：

```text
飞机1：指令/遥测 tcp://192.168.1.56:8001
       艾晟原始帧 udp://192.168.1.56:9000
       JSON外发 udp://192.168.1.56:9100
       RTSP rtsp://192.168.1.56:8554/aisheng_d75_1
飞机2：指令/遥测 tcp://192.168.1.56:8002
       艾晟原始帧 udp://192.168.1.56:9001
       JSON外发 udp://192.168.1.56:9101
       RTSP rtsp://192.168.1.56:8554/aisheng_d75_2
```

02 场景为每个 PX4 SITL 实例启动一个遥测桥：两轴使用 `dyt_udp_bridge` 接收 JSON；艾晟和A2416A复用 `aisheng_udp_bridge` 接收 `55 AA 68`、104字节原始帧；中科使用 `zhongke_udp_bridge` 接收 `EE 16`、32字节原始帧。PX4只监听 `9000+i`，不监听厂家JSON的 `9100+i`。`interfaces.tsv` 对两轴保留 `dyt_udp`，厂家机型记录 `aisheng_binary_udp` 或 `zhongke_binary_udp`，并另列 `json_forward_udp`。

两轴机型的 JSON `tracking_gate_w`、`tracking_gate_h` 分别映射为 uORB 的波门宽度和高度，保留 `uint16` 类型。输入接受 0～65535 的有限数值，并按四舍五入（0.5 进 1）转换为整数像素；各字段缺省为 0，负数、越界或非数值会拒绝整包。

吊仓/导引头网关、地面站与视频处理功能由资产仓提供，场景负责逐机启动网关并配置接口。`rocket_two_axis_pod` 打印的地面站命令调用资产仓 `run.sh`，由启动器选择并检查地面站 Python 环境；使用 `--decoder nvdec` 硬解，以及 `--no-manage-bridge` 连接场景已启动的网关，关闭地面站窗口不会停止场景网关。

`rocket_aisheng_d75` 与 `rocket_aisheng_d65` 地面站均保留“发送艾晟报文”JSON输出，`--forward-host/--forward-port` 预置为 `9100+i`；新的“发送二进制报文”逐字节转发已校验原始帧，`--binary-forward-host/--binary-forward-port` 预置为PX4的 `9000+i`。两路独立且可同时开启，启动时均关闭；正常测试中机载自动转发与地面站备用二进制转发只启用一个来源。

艾晟完整 JSON 使用 `msg/DytAishengTelemetry.msg` 的 37 个字段，保留四个目标槽位；它只用于地面站外发，不进入 PX4 SITL。PX4 直接校验104字节原始帧并发布 `dyt_aisheng_telemetry`。

最新资产仓的两轴吊仓、艾晟和A2416A导引头网关均使用 NVIDIA 硬件编码，场景默认使用 `nvenc`；`--encoder` 保留用于显式配置，但当前只接受 `nvenc`。A2416A启动前同时检查可加载的H.264 NVENC、`nvh264dec`、H.264 RTP/parser及`shmsink/shmsrc`，不提供软件回退。

## 目标惯性 LOS 遥测采集

`check_target_los.py` 验证正式 02 场景的两轴协议 v8、目标 NED 惯性视线角速度、机械 `gyro_*` 映射与16字段实际JSON UDP。该工具连接默认 `rocket_two_axis_pod` 的 JSON/RTSP 网关；厂家机型的二进制验收由各导引头组件测试覆盖。

```bash
../px4-gazebo-assets/.venv-linux/bin/python scenarios/02_rocket_two_axis_pod/check_target_los.py \
  --duration 120 --finish-file /tmp/scenario02-los.finish \
  --output /tmp/scenario02-los-evidence
# 另一个终端中创建finish文件，正常提前结束；开始前该文件应不存在
# touch /tmp/scenario02-los.finish
```

默认连接首机 UDP `127.0.0.1:8770`、`/uav_1/pod/telemetry` 和本场景 Gazebo 分区。生产 `UdpClient` 与 `TelemetryForwarder` 将遥测转换并发送至临时回环 UDP；脚本核对16个字段（含 `timestamp`）、机械 `gyro_*` 与 `pitch_los_rate/yaw_los_rate` 的独立来源及 ±20°/s 限幅。`gate_x/gate_y`取原始跟踪框中心并按half-up转为JSON整数，失效发送0/0。去掉Unix毫秒 `timestamp` 后比对其余15个测量字段。

独立真值取自带仿真时间戳的 Gazebo `pose/info` 与 `dynamic_pose/info`，由目标位置重建 NED 方位角和仰角的中心差分。默认差分半窗 `0.04 s`、相对位置最大误差 `0.1 m`、角速度最大误差 `0.8°/s`。

采集窗口应包含至少 20 份可独立对照的有效运动目标 LOS，以及停止后 LOS 无效、外部值 `0.0/0.0` 的样本。界面仍沿用已有 track 状态。工具仅在显式提供 `--action-file /tmp/scenario02-los.actions.jsonl` 时执行逐行 JSON 吊舱验收动作，例如 `{"cmd":"aim","yaw":0,"pitch":-60,"timeout":20}` 通过现有手动速度接口反馈对准机械角；`{"cmd":"manual","yaw":0,"pitch":-10,"duration":2}` 连续发送有限时长的速度流后归零；`{"phase":"stop","cmd":"stop"}` 退出跟踪。`set_vision_mode`、`track`、`home` 和 `reset_axis` 沿用生产协议；未指定动作文件时只采集，不主动改变吊舱状态。动作文件应从空文件开始，尚未锁定时不能将采集结果解释为跟踪验收通过。

输出目录包含每秒更新的 `latest.json`、压缩原始记录 `samples.json.gz`、独立逐样本误差 `independent_scores.json` 和最终 `summary.json`；每 20 秒输出进度。工具正常结束或受控异常时先保存原始证据，再生成结果；只有最终 `summary.json` 明确为 `passed` 才表示本次检查通过，历史或中断采集不代替当前结果。

## 测试

当前v8单机组合飞机的目标惯性LOS、机械gyro、UDP→uORB、原生MAVSDK航线、落地、机械/光学接口及RTSP验证见[验证报告](docs/validation.md)；摘要在`docs/target_los_validation.json`，原始记录与源码快照保存在同级资产仓的装配模型测试目录。

```bash
python3 -m unittest scenarios/02_rocket_two_axis_pod/test_zhongke_launcher.py
python3 src/modules/simulation/zhongke_udp_bridge/test_binary_parser.py
python3 src/modules/simulation/zhongke_udp_bridge/test_sitl_udp.py
python3 -m unittest scenarios/02_rocket_two_axis_pod/test_prepare_world.py
python3 -m unittest scenarios/02_rocket_two_axis_pod/test_target_manager.py
python3 -m unittest scenarios/02_rocket_two_axis_pod/test_radar_manager.py
python3 -m unittest scenarios/02_rocket_two_axis_pod/test_collision_manager.py
python3 -m unittest scenarios/02_rocket_two_axis_pod/test_mesh_collision_bounds.py
python3 -m unittest scenarios/02_rocket_two_axis_pod/test_gimbal_validation_math.py
bash -n scenarios/02_rocket_two_axis_pod/start.sh
bash -n scenarios/02_rocket_two_axis_pod/stop.sh

cmake -S scenarios/02_rocket_two_axis_pod/gui \
  -B scenarios/02_rocket_two_axis_pod/gui/build \
  -DSCENARIO02_BUILD_GUI=ON -DBUILD_TESTING=ON
cmake --build scenarios/02_rocket_two_axis_pod/gui/build
ctest --test-dir scenarios/02_rocket_two_axis_pod/gui/build --output-on-failure

# 独立 Gazebo 分区：零速碰撞、三维姿态、实际部件偏置与接触去重
python3 scenarios/02_rocket_two_axis_pod/test_collision_integration.py

# 独立 headless Gazebo：单靶兼容、四机编队、轨迹、QGC、碰撞与清理
python3 scenarios/02_rocket_two_axis_pod/test_target_command_integration.py

# 独立 Gazebo 分区：当前9个CAD mesh、局部中心、节点变换及活动关节交会
python3 scenarios/02_rocket_two_axis_pod/test_mesh_collision_integration.py

# 使用独立 Gazebo 分区进行雷达端到端冒烟测试，不启动 PX4
python3 scenarios/02_rocket_two_axis_pod/test_radar_integration.py \
  --metadata ../px4-gazebo-assets/worlds/geo_32_217857_119_105878/metadata.json

# 场景已经使用 --gui 启动后，联合验证靶机目标与雷达航迹
GZ_PARTITION=px4_scenario_02_rocket_two_axis_pod GZ_IP=127.0.0.1 \
  python3 scenarios/02_rocket_two_axis_pod/test_live_radar_target.py --duration 5

# 双机场景：从运行 world 自动识别组合机型，复用对应资产仓地面站客户端
../px4-gazebo-assets/.venv-linux/bin/python \
  scenarios/02_rocket_two_axis_pod/test_gimbal_interfaces.py -n 2
```

接口测试需要资产仓已配置的地面站 Python 环境。`rocket_two_axis_pod` 分支验证双轴转动、逐机控制隔离、四端限位和独立光学/轴心真值，结束时回零，执行期间不要同时人工控制吊仓。`rocket_aisheng_d75` / `rocket_aisheng_d65` 分支通过对应控制端口在同一 socket 收到连续二进制遥测，再执行对应地面站“发送艾晟报文”的实际发送路径，通过临时回环端口核对完整 JSON 字段和四目标数组；该分支不操纵导引头、不向 PX4 注入测试遥测。两轴视频身份与帧表绑定可复用资产仓的 `scenarios/geographic_rocket_two_axis_pod/check_rtsp_binding.py`，分别指定各机 ID、UDP 端口和输出目录；该工具只读取遥测与视频。

启动场景后，可使用原生 MAVSDK 通过 `14580+i` 依次控制飞机完成 20 米见方的闭合航线，并验证实际水平位移、爬升、航线完成、返航和落地。场景以 `--wind-speed 10 --wind-direction 0` 等参数启动时，同一测试用于确认火箭机在该恒定风况下仍能完成航线、RTL、落地和解除解锁；现有通过条件不增加横向偏差或无风/有风性能对比阈值：

```bash
# 从 192.168.1.100 测试 192.168.1.56 上的一架 SITL
bash scenarios/02_rocket_two_axis_pod/test_mavsdk_route.sh -n 1 \
  --sitl-host 192.168.1.56 \
  --mavsdk-prefix /home/firefly/code/3rdparty/common/mavsdk/v3.17.4/arm64/ubuntu22.04
```

航点以各架飞机测试开始时的实时 GPS 位置为原点，因此适用于本 world 的地理坐标和多机出生偏移。多机按顺序测试，未轮到的飞机保持地面待命。构建脚本只链接已有 `libmavsdk.so` 编译小型测试程序，不会重新编译 MAVSDK 库；也可通过 `--mission-bin` 直接指定已经编译好的程序。

测试应在独立机器上运行。当前 `v4.0.6-udp-dyt` 的 `udpout://HOST:PORT` 会在测试机本地绑定同一个端口；若测试程序和 PX4 在同一台机器，`14580+i` 会与 PX4 自己的端口冲突。`--sitl-host` 因此为必填参数。

场景会在运行时机体副本中将 `EKF2_HGT_REF` 设为 GPS。该 world 的 GPS 海拔与气压高度原点不同，使用气压高度参考会使全局高度无效，PX4 因而拒绝 Mission 模式解锁；资产仓原文件不会被修改。

## A2416A捷联导引头

A2416A组合使用 `assembledmodels/rocket_jielian_a2416a` 的动态生成器。相机与机体刚性连接，光轴沿机体 `+Z`，不含机械转动关节；场景只允许 `sim_truth`，把本次全部 `rocket_jielian_a2416a_<id>`、`xiaomotuo` 和 `xiaobianfu` 注册为真实飞机目标。GUI的飞机定位列表和碰撞监控使用 `rocket_jielian_a2416a_` 前缀。雷达过滤己方捷联组合，仅输出靶机航迹，不泄露实体名到航迹报文。

场景为每架飞机启动一个A2416A二进制TCP网关，并启动单个共享H.264 RTSP服务统一监听 `8554` 端口。控制/遥测TCP端口从8001递增（导引头侧监听，客户端主动连接后立即持续推流），网关到RTSP的本机RTP端口从7001递增，视频路径按飞机序号挂载为 `/jielian_a2416a_1`、`/jielian_a2416a_2` 等。RTSP服务启动即以常驻接收器绑定各机RTP端口，通过共享内存媒体源支持首次连接和断线重连；所有端口启动前检查占用；`stop.sh`同时按PID文件和A2416A进程路径清理网关及RTSP服务。

每次启动会生成只属于当前运行的逐机地面站配置：

```text
/tmp/px4-scenarios/02_rocket_two_axis_pod/ground_station/aircraft_<id>.ini
```

启动器生成的INI将JSON外发预置为 `9100+i`，将原始二进制备用转发预置为PX4的 `9000+i`。地面站两个转发按钮默认关闭；`aisheng_udp_bridge` 只接收104字节原始帧。

双机接口示例：

```text
飞机1：指令/遥测 tcp://192.168.1.56:8001
       艾晟原始帧 udp://192.168.1.56:9000，JSON外发 udp://192.168.1.56:9100
       RTSP rtsp://192.168.1.56:8554/jielian_a2416a_1
飞机2：指令/遥测 tcp://192.168.1.56:8002
       艾晟原始帧 udp://192.168.1.56:9001，JSON外发 udp://192.168.1.56:9101
       RTSP rtsp://192.168.1.56:8554/jielian_a2416a_2
```


## 中科D80

中科组合使用 `assembledmodels/rocket_zhongke_d80` 的动态装配生成器，保留火箭机外形并使用顶部水平安装：中科底座在机体顶部、零位光轴朝机体+Z，安装高度0.289 m。默认组合质量4.955 kg，实际质量从源 `models/gimbals/zhongke-d80/parameters.ini` 继承。模型由正常刚体物理驱动，PX4启动后保持待命，不自动解锁或飞行。

```bash
# 双机、真实相机、标准中科二进制 UDP 和逐机 RTSP
bash scenarios/02_rocket_two_axis_pod/start.sh \
  --aircraft-model rocket_zhongke_d80 --gui -n 2 --advertise-host 192.168.1.56

# 全局停止场景
bash scenarios/02_rocket_two_axis_pod/stop.sh
```

启动器使用公共资产检查、构建、模型生成、world 准备、Gazebo、PX4 和碰撞致损流程，默认提供靶机 command 服务；`--gui` 启用公共地图、靶机控制面板和雷达管理服务。控制器使用中科插件配置。`GIMBAL_PYTHON` 可指定网关和生成器解释器；未设置时，中科优先使用资产仓 `models/gimbals/.venv-zhongke-d80/bin/python`。启动进程前检查基础 Python、Gazebo 和 NVENC 视频依赖；缺失时先按基础组件 `models/gimbals/zhongke-d80/scripts/setup.sh` 配置环境。

每机控制/遥测 UDP 从 `8880` 递增，PX4原始帧接收 UDP 从 `9000` 递增，JSON外发从 `9100` 递增，RTSP 统一共享端口 `8554`（路径 `/zhongke_d80_i`），MAVSDK 从 `14580` 递增。PX4接收经校验的32字节中科原始帧，不接收JSON。

源性能 INI 保存质量、机械、光学等参数；场景通过 CLI 传递实体、飞机编号、world、目标名单、UDP 和 RTSP 接口覆盖。模型与网关从同一源 INI 和同一组运行参数计算有效配置及 hash，注册本场景全部飞机和精确名称 `xiaomotuo`、`xiaobianfu`。场景不生成逐机性能或地面站 INI，不读写 `session.ini`。修改性能时编辑源性能 INI 后重新启动。

中科仅支持 `sim_truth`；手动、回零、双击指点、自动锁定和停止沿用基础中科组件。默认最远发现距离300 m，仅限制初选/重选，已锁超距继续。直立机体时零位看+Z，pitch=-80°看向机体+X上方约10°；pitch=-90°才接近水平且yaw对视线存在退化。应选择当前视场内、机械可达且300 m以内的空中目标进行初选验收。靶机面板默认2 km距离超出中科发现范围，需选择可见近距目标。

启动输出每机完整地面站命令，操作者在独立终端启动。例如第一架：

```bash
GIMBAL_PYTHON=../px4-gazebo-assets/models/gimbals/.venv-zhongke-d80/bin/python
"$GIMBAL_PYTHON" ../px4-gazebo-assets/models/gimbals/zhongke-d80/ground_station/ground_station.py \
  --config ../px4-gazebo-assets/models/gimbals/zhongke-d80/parameters.ini \
  --udp-host 192.168.1.56 --udp-port 8880 \
  --rtsp-url rtsp://192.168.1.56:8554/zhongke_d80_1 --window-title Aircraft1ZhongkeD80
```

地面站保留“发送中科报文”JSON输出，默认目的为 `ADVERTISE_HOST:9100+i`；独立的“发送二进制报文”将原始32字节帧发往 `ADVERTISE_HOST:9000+i`。两路可独立或同时开启，默认均关闭。

场景逐实例启动 `zhongke_udp_bridge` 接收 `EE 16`、32字节原始帧，完成小端与协议倍率转换后发布 `dyt_zhongke_telemetry`；uORB `timestamp` 使用 PX4 本机 hrt 微秒。

地图中每机保留无碰撞橙黄色 `POD_LOCATION_MARKER_<id>`；GUI的“飞机定位与跟随”使用中科实体名。浏览相机近裁剪0.005 m，可在公共分区通过 `/gui/camera/view_control/sensitivity` 设置0.1；近景缩放先将鼠标指向实体表面、右键缓慢拖动。浏览相机与吊舱视频相机的光学设置分别生效。
