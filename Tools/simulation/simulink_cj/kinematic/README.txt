独立运动学基座验证

当前能力与范围
  私有 ACCELERATION 后端、共享 C ABI 状态桥和 Gazebo driver 已实现。
  driver/backend/inertia 直接测试及 D75 的 1 ms、4 ms 自动场景已通过。
  四种组合模型与合成轨迹双机自动验收已通过，具体数据见验收结果.txt。
  run_case.py 支持合成轨迹、严格状态 CSV 和按请求调用真实.so的CJ进程。
  PX4 UDP 飞控闭环尚未接通；风和地形尚未从 Gazebo 实时查询并送入 CJ。
  本目录的独立运行不启动 PX4；合成轨迹和 CSV 回放不需要 MATLAB。

工作区与依赖
  以下命令从 PX4 仓库根目录执行。PX4 和相邻资产仓必须均在 simulink-sim：
    python3 -B Tools/simulation/simulink_cj/check_workspace.py
  构建、运行和分析入口会执行同样检查，允许工作区存在未提交修改。
  dependencies.ini 锁定上游版本、下载地址和 SHA256；build.py 仅下载、
  校验和解包第三方依赖，不执行 apt install，不覆盖或升级系统 Gazebo/DART。
  当前使用系统 Gazebo Sim 8、gz-physics 7 和 DART 6.13 runtime；私有开发头
  与上游源码放在 PX4 仓库同级的 cj-sim-deps/：
    downloads/：校验后的归档和 deb。
    gz-physics-7.8.0/：只读上游，编译前对照原始归档核查 dartsim/src 文件。
    prefix/：通过 dpkg-deb -x 解包的私有开发依赖，不是系统安装目录。
  backend/ 中的分支源码派生上游实现，不修改缓存内的第三方源码。
  构建产物、运行副本和新证据均放在本目录 _local/，不覆盖既有 G2/G3 证据。
  场景运行使用/usr/bin/python3及Gazebo的gz.transport13/gz.msgs10绑定；
  CJ转换/worker需要NumPy。当前支持本机Linux x86_64环境。

构建与直接测试
    /usr/bin/python3 -B Tools/simulation/simulink_cj/kinematic/build.py --prepare-only
    /usr/bin/python3 -B Tools/simulation/simulink_cj/kinematic/build.py --jobs 2
    ctest --test-dir Tools/simulation/simulink_cj/kinematic/_local/build --output-on-failure
  --prepare-only 只准备依赖，不构建。依赖已有且校验一致时复用本地缓存。
  私有库位于 _local/build/lib/：
    libcj-physics-dartsim-plugin.so：物理引擎，注册名 cj::physics::Plugin。
    libcj-prescribed-state.so：跨 DSO 共用的状态桥，不能分别静态复制状态。
    libcj-kinematic-driver.so：Driver逐步提交状态，Coordinator协调同world多机请求批次。
    libcj-gazebo-environment.so：提前采集当前world的真实环境快照。
  tests/driver_test.cc、backend_test.cc、inertia_test.cc 分别覆盖输入约束、
  原生后端与接触、基座加速度和转动对动态机械链的惯性作用。
  tests/parallel_test.cc覆盖真实多socket先发后收、整批失败、暂停、重复登记及清理。
  正式env_v1驱动的parallel_requests=true由world Coordinator(-150)统一调度，位于
  环境采集(-200)之后、Driver(-100)之前；合成/CSV/legacy验证路径缺省保持原方式。
  同一步全部响应校验成功才开放批次；任一机错误、成员变化或时钟reset均要求重建运行。
  性能采集与嵌套span口径见PERFORMANCE.txt。

独立场景入口
  每次使用新的 --name；同名 _local/runs/<name>/ 已存在时拒绝覆盖。
  D75 单机合成轨迹，自动运行控制与暂停/恢复检查：
    /usr/bin/python3 -B Tools/simulation/simulink_cj/kinematic/run_case.py --name d75_check_001 --model rocket_aisheng_d75 --count 1 --step 0.001
  4 ms 或双机分别使用 --step 0.004、--count 2。
  --model 可选 rocket_aisheng_d75、rocket_two_axis_pod、rocket_zhongke_d80、
  rocket_jielian_a2416a。A2416A 是固定捷联导引头，没有机械云台伺服关节；
  不能对它套用机械转轴、机械限位或伺服回零的验收条件。
  --no-disturbance 关闭根外力/力矩，用于与同轨迹受扰组比较。
  --tracking-only 缩短为跟踪阶段；--prepare-only 只生成运行副本。
  --duration 指定合成场景时长；CSV 模式按文件最后时间结束。

  逐步运行 CJ 动态库（当前参考输入为2秒D75片段）：
    /usr/bin/python3 -B Tools/simulation/simulink_cj/kinematic/run_case.py --name cj_live_001 --cj-input Tools/simulation/simulink_cj/g2/wind_current/g2_wind_input.csv
  --cj-library 可指定兼容的 .so，默认 g2/build_wind/libcj_g2_plant.so。
  --count 2 时每机独立进程、socket和一份模型状态，不共享生成代码的全局状态。
  --step .004 时每个Gazebo请求内部推进4个1ms的CJ主步，不改变模型步长。
  --cj-input 与 --source-csv 互斥；输入23列为time、motor1..4、terrain1..15、
  wind_n/wind_e/wind_d（NED m/s）。输入来自文件，尚未接PX4或Gazebo环境查询。
  driver→worker 使用本机Unix socket作G3步进验证：请求16字节LE起止纳秒，
  响应336字节CJKinematicsFrame ABI v1。它不是正式PX4 UDP协议。
  每次请求严格对应本步起终点；暂停不请求、不积分；超时/断链/错序立即失败。
  支持暂停/恢复；world reset、回放倒带需结束后以新名称重建，不支持原地复位。
  实际CJ运行目前验证D75固定名义CG转换，其他载荷需核对其参考点外参。
  2秒片段仅证明计算、坐标和场景传递，不证明闭环飞行或长时间稳像。

  严格状态 CSV 回放：
    /usr/bin/python3 -B Tools/simulation/simulink_cj/kinematic/run_case.py --name csv_check_001 --model rocket_aisheng_d75 --step 0.001 --source-csv /绝对路径/trajectory.csv
  CSV 必须包含以下 20 列，允许重排列次序：
    time,px,py,pz,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,ax,ay,az,alphax,alphay,alphaz
  time 单位秒，从 0 开始严格递增，必须覆盖每个物理步的起点和终点。
  不插值、不外推、不重复末帧；缺少端点或存在非有限数值时拒绝运行。
  p 为 base_link 原点位置，q 为模型 FLU 到世界 ENU 的单位四元数 wxyz；
  v/w/a/alpha 均为世界量，单位分别为 m/s、rad/s、m/s²、rad/s²。
  a 是惯性系经典加速度，不是 IMU 比力；不能直接将 CJ 的 FRD/NED 原值
  或 CG 位置当作此接口输入。CJ 坐标与固定名义 CG 杆臂转换见 cj_playback.py。

人工查看
  逐步操作、当前进度和判据见GUI验收记录.txt；人工结果不由自动PASS代替。
  自动候选通过后，可用新名称加 --gui 打开独立窗口：
    /usr/bin/python3 -B Tools/simulation/simulink_cj/kinematic/run_case.py --name d75_manual_001 --model rocket_aisheng_d75 --step 0.001 --gui
  在实体树定位黄色 CJ_BASE_LOCATION_MARKER，可找到附近的飞机及顶部吊舱。
  GUI配置为各机加入独立Camera图像面板；界面观感仍需人工确认。
  该入口仍执行自动控制流程，完成后结束本次进程；不启动正式场景网关或 PX4。
  不需要 MATLAB，也不要为结束独立验证而调用正式场景 stop.sh。

证据与判读
  运行目录包含 case.json、world.sdf、run.json、server.log、逐机 states_<id>.csv、
  schema_<id>.json、observer_<id>.json 及控制/遥测/图像/暂停证据。
  case.json 记录输入、分支、源码及库 SHA256，run.json 记录实际进程和完成状态。
  分析已完成的运行：
    /usr/bin/python3 -B Tools/simulation/simulink_cj/kinematic/analyze_case.py Tools/simulation/simulink_cj/kinematic/_local/runs/d75_check_001
  输出 analysis.json 和 分析报告.txt。run.json 的 completed 表示运行流程结束，
  不等于分析验收 PASS。相同轨迹的有/无扰动运行可再用 --compare 指向另一目录。
  cj_worker_<id>.jsonl逐样本记录原始23列输入、75列输出、模型真实sample_time、
  请求/响应序号和转换后的状态，manifest记录.so/输入/转换代码摘要。
  freeze_evidence.py --name <新名称> --runs <已结束运行目录> ...可固化源码、
  库、输入和原始证据，并生成SHA256清单；原件保留，版本缺失明确报告。

  states CSV 中 expected_root 是 simTime 终点，command_root 是 simTime-dt 起点。
  pre_* 是 Physics 运行前的 ECM 采样；actual_* 是 Physics 同步后的 ECM 结果。
  native_start_root：规定初态写入后、DART 求解前读取的原生状态。
  native_integrated_root：DART 求解后、原生端点约束前的真实积分状态。
  native_root：原生端点约束后读取的终点状态。
  native_valid/native_fresh、native_seq/native_time 必须与本步帧相符；
  native_is_kinematic 必须为 1，native_actuator_type 必须为 ACCELERATION（4）。
  单看终点命中不足以证明单向运动学：还需比较有/无外力时的 integrated 原态，
  并检查动态机械链的惯性响应。observer 文件在暂停时仍更新墙钟采样序号，
  用于证明暂停期间真实状态不动，而不是重复读取同一份 CSV 行。

物理职责与离散边界
  外部状态源负责规定机身六自由度；DART 保留装配、动态云台、传感器和碰撞几何。
  只有登记了完整命令的模型根 FreeJoint 转为 ACCELERATION，其他模型保持原行为。
  backend 在每步求解前设置规定的 p/q/v/w/a/alpha，使用 DART 接口完成经典、
  spatial 与广义加速度转换，每步重发 commands；实际求解中根已是 kinematic。
  DART 按本步规定加速度推进机械链，随后在 native DART 内约束外部给出的终点，
  保留子关节状态，再由原 Physics 系统读取 native FrameData 同步 ECM。
  driver 的 PostUpdate 只读，未用步后 ECM Pose/Velocity 覆写冒充运动学求解。
  每步强制上报受控模型 link，保证静止和停稳时速度组件也刷新。
  这是有限步长下的单向耦合，不能声称步内连续轨迹与外部求解器完全相同。
  改变步长仍需验证加速度、转动和机械链误差；端点约束不等于消除积分离散误差。
  云台和接触反作用不回写外部机身动力学。接触保留精确几何与原碰撞过滤规则，
  可用于检测和致损事件；不会自动成为 CJ 的地面或撞击响应闭环。

运行隔离
  run_case.py 为每次运行生成独立 world、partition、模型和逐机话题。
  吊舱控制器构建在 _local/build_gimbals/，不覆盖资产仓 controller/build。
  只回收本次创建的进程组，不调用正式场景 start.sh/stop.sh，不停止已有主场景。
  正常默认场景仍使用既有飞行动力学；本目录能力尚未接入该默认启动流程。
  新场景先暂停启动，确认全部实例命令话题连接就绪后统一推进。
  driver observer提供逐机真实时钟，stats话题仅作补充，不依赖短片段建连速度。
  分支不隔离 GPU 与 CPU 负载，独立运行仍会共享本机硬件资源。

目录索引
  include/cj_kinematic.h、bridge.cc：逐帧 C ABI 与共享状态。
  backend/：私有 ACCELERATION 求解与 native 端点约束。
  driver.cc：状态源、扰动和证据记录。
  build.py、dependencies.ini、CMakeLists.txt：可复现的私有构建。
  run_case.py、analyze_case.py、validate.py：独立生成、运行与自动分析入口。
  cj_playback.py：CJ 输出坐标/杆臂转换及离线状态生成。
  cj_worker.py：每机独立、按Gazebo请求推进的CJ动态库进程。
  freeze_evidence.py：本地证据固化与摘要校验。
  tests/：直接后端、driver、惯性和状态源测试。
