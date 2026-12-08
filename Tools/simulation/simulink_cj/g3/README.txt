CJ 与 Gazebo 的 G3 独立 raw 机械兼容性验证

验证对象与路径
  本目录路径由各脚本的 __file__ 定位；check_workspace.assert_workspace()
  定位 PX4 及默认相邻的 px4-gazebo-assets，要求两仓均在 simulink-sim。
  开发期允许存在未提交修改；脚本不 fetch、pull 或切换分支。
  fixture/aircraft.sdf 为仓内 rocket_aisheng_d75 完整装配夹具。
  assets/rocket_aisheng_d75 提供夹具引用的仓内网格；prepare 不复制外部资产，
  不读取正在运行的场景或外部临时 world。资产仓源码始终只读。
  保留 D75 控制器、真实吊舱关节、机械限位、活动件重力、碰撞与双相机。
  相机位姿/视场保持夹具配置，图像尺寸为 640×360。
  载机电机/气动插件从运行副本移除，载机固定件关闭重力。

能力与边界
  用已知平移/转动轨迹代替外部动力学输出，在独立 Gazebo partition 运行。
  raw 探针只提交模型位姿与 link 速度命令，不覆盖物理计算后的反馈。
  本目录raw探针不实现kinematic基座，也不修复raw模式下的重复积分与静止时
  ECM速度刷新问题。当前运动学基座实现及验收入口见../kinematic/README.txt；
  两类工具的物理职责和结果分别判读。
  不连接 PX4、不发送飞控 UDP，不代替单机闭环验收或 CJ 动力学数值对照。
  既有正在运行的场景不参与控制；退出仅停止本次启动的 Gazebo 进程组。

检查内容
  机体位置/姿态/线速度/角速度与外部轨迹的误差及外力扰动影响。
  刚性安装座的姿态与速度传播，静止后反馈是否仍有非零速度。
  有效目标跟踪时的真实 sensor 光轴、图像、遥测和控制命令响应。
  正负限位、反向退出、回零；暂停期间仿真时间保持与恢复推进。
  位置/姿态严格阈值为 1e-6 m/rad；1 mm/0.1° 仅作误差量级参考，
  容差达标不能等同于没有重复积分。
  吊舱限位允许 0.5° 测量容差，速度上限 60.5°/s。
  跟踪参考为有效 TRACK 且中心误差 <1° 连续至少 1 s；
  真实相机光轴另行分析，不能只看控制器推导的四元数。

复现命令（在 PX4 仓库根目录执行，运行名必须为新的单层目录名）
  python3 -B Tools/simulation/simulink_cj/check_workspace.py
  python3 -B Tools/simulation/simulink_cj/g3/prepare.py --name raw_1ms --step .001
  /usr/bin/python3 -B Tools/simulation/simulink_cj/g3/run_probe.py raw_1ms
  python3 -B Tools/simulation/simulink_cj/g3/analyze.py Tools/simulation/simulink_cj/g3/runs/raw_1ms

构建与隔离
  run_probe 在启动 Gazebo 前复查两仓分支并执行 CMake 增量构建：
    build/lib/libcj-g3-probe.so：本目录 probe.cc 的独立探针。
    build_gimbal/lib/libgz-aisheng-d75-controller.so：当前资产分支的 D75 控制器。
  gimbal 的 -S 指向资产仓源码，-B 始终指向本目录 build_gimbal；
  不读取资产仓原 controller/build 中的库，不向资产仓写入编译产物。
  运行 world 显式引用上述独立库；插件搜索路径只加入这两处独立产物目录。
  CMake configure 阶段调用 check_workspace.py，分支不符会立即拒绝配置。
  仅构建探针时也可执行：
    cmake -S Tools/simulation/simulink_cj/g3 -B Tools/simulation/simulink_cj/g3/build
    cmake --build Tools/simulation/simulink_cj/g3/build --target cj-g3-probe -j2
  依赖 Gazebo Sim 8、gz-plugin2、gz-transport13、gz-msgs10、OpenCV 与 CMake；
  run_probe 使用的 Python 还需要 gz.transport13 和 gz.msgs10。

证据（均在本目录 runs/<运行名>）
  world.sdf：实际运行夹具，prepare 检查所有网格可在当前仓库本地解析。
  manifest.json：源夹具/世界指纹、网格路径、准备及运行时两仓 branch/head/tree、
    仓库差异指纹与实际独立插件库指纹。
  states.csv：每个物理步的外部轨迹、物理反馈及关节/真实相机状态。
  commands.jsonl、results.jsonl、telemetry.jsonl：命令与真实反馈。
  stats.jsonl、run.json：时间、暂停恢复、运行状态与两仓基线。
  image_*.pb：gz.msgs.Image 原始图像；server.log：Gazebo 输出。
