正式 CJ / Gazebo 运行链路

状态与边界
  运行代码提供每机CJ进程、标准PX4 UDP/HIL、真实World环境采集、运行world后处理、
  独立rootfs/partition和登记式定向停止。正式模型ABI2已交付，隔离场景单机正常起降已通过。
  真实Gazebo环境读取、真实PX4 UDP自举/暂停恢复、生命周期与数学接口已分别验证。
  真实CJ动态库已通过单机/双机未解锁联通，以及单机正常解锁/起飞/短时悬停/降落。
  正式完整业务场景仍待联合验收。
  缺少兼容模型时，CJ模式在创建目录/构建/启动之前明确拒绝，不回退旧动力学。

入口与配置
  从PX4仓库根目录执行：
    bash scenarios/02_rocket_two_axis_pod/start.sh --simulink
    bash scenarios/02_rocket_two_axis_pod/stop.sh --simulink
  --simulink是无值开关，最多指定一次；不接受参数值或等号赋值。
  直接调用内部launcher.py或stop.py也必须显式添加--simulink，不允许隐式进入CJ路径。
  省略开关时完整沿用原流程，不读取本目录配置或加载私有库。
  CJ模式只读取config.ini；CJ_RUNTIME_CONFIG可指定另一份INI。
  配置路径相对PX4仓库根目录，生效配置写入每次run/effective.ini。
  协调器常驻前台，显示运行中后保持监督；各服务stdout/stderr写入run/logs/<服务名>.log。
  终端显示接口信息和协调状态；查看PX4、Gazebo或视频输出可另开终端读取对应日志。
  支持 --aircraft-ids <编号列表>（逗号分隔 1～10，与 -n/--count 互斥）按编号单独或子集启动对应实例。
  CJ模式不与本场景默认实例（px4_scenario_02_rocket_two_axis_pod）或占用目标实例集合 / 重叠端口的槽位并行；但放行宿主机上运行于独立分区与非重叠实例段的其他槽位（如 PX4 Ops 槽位 B，instance 10+）。发现冲突时拒绝启动，绝不自动停止对方。
  afly5尚未对接CJ，CJ模式明确拒绝；省略开关时沿用原规则。

构建
  start.sh --simulink 启动时会自动校验默认 libcj_plant.so 与生成C源码指纹，缺失或源码更新时自动执行 CMake Release 重建；也可手动运行：
  python3 -B Tools/simulation/simulink_cj/check_workspace.py
  cmake -S Tools/simulation/simulink_cj/runtime -B Tools/simulation/simulink_cj/runtime/_local/build -DCMAKE_BUILD_TYPE=Release
  cmake --build Tools/simulation/simulink_cj/runtime/_local/build -j2
  生产模型使用model_source/generated/linux_ert/code/CJ_Gazebo_Plant_ert_rtw；不手改生成C文件。
  私有Gazebo库使用kinematic/CMakeLists.txt，环境插件与driver共用一个状态桥DSO。
  runtime/_local/env_probe_build是环境探针的独立构建，config默认路径可显式配置。
  不替换系统DART/Gazebo或资产仓原有build；原共享ROMFS不改。

数据合同
  CJModel ABI2：Environment=25 doubles；NavInit=16 doubles；Output=75 doubles。
  Env包含NED重力/风、K/Pa/kg每立方米/m每秒的大气四量和terrain15。
  地形仅元素0是CJ消费的CG支撑参考面，其余14项保留0；原始地形另记，不增加完整坡面接触物理。
  NavInit为CG位置NED、速度FRD、FRD->NED四元数wxyz、角速度FRD、地理原点LLA。
  每进程initialize一次；t0只输出、不积分。模型更换通过停止后启动新进程完成。
  prepare每时刻只提交一次MAJOR离散采样；evaluate和端点仅MINOR预览。
  advance恰好推进1ms，不以旧控制提前提交未来10ms电机状态，不多走一步。
  Gazebo默认4ms一主步，环境和控制采样保持覆盖4个CJ子步；暂停不推进。
  HIL执行器不是逐步完成ACK，等待窗口有界；自举用安全零输入且有活动时间超时。
  控制接收先非阻塞读取；已收到当前仿真步时间戳的有效执行器样本时直接使用，不再等待下一包。
  只有旧步样本、非执行器消息或尚无控制时，仍使用control_wait_s有界等待并执行原有失联检查。
  simulation.parallel_requests默认true：world协调器在环境采集后、各机driver前执行。
  同一步先采集全部起点和环境、发出所有请求，再收齐并验证完整批次；各CJ/PX4进程并行推进。
  整批成功后各driver才消费本机端点并提交共享桥，所有飞机使用相同起止时间，不外推、不复用旧批次。
  一机断开、错帧或非法状态会使整批失败；暂停不发请求，运行中增删受控成员或reset要求重建运行。
  parallel_requests=false保留同一组库的串行路径，供性能对照及回退；该项仅由CJ入口读取。

环境与传感器
  env_v1显式请求256B，含实际base出生/运动状态、World重力/风、海平面大气配置及原点。
  不指定新协议时，既有16B验证driver协议保持原样。
  大气高度=World spherical reference elevation+CG世界z。
  地形在名义支撑点实际ENU XY查询；支撑点取装配固定spawn_z所定义的base FLU(0,0,-spawn_z)。
  terrain0=真实地面NED高度-(R_nb*support_offset_FRD).z，使旧Ground比较的CG高度等效于支撑点接地。
  日志分别保留真实地形、支撑点位置和有效CG支撑面；该名义点保留原出生约5mm间隙，不是完整几何接触。
  大气按海平面温度/压力/梯度和静力方程计算，rho=P/(287.05*T)，a=sqrt(1.4*287.05*T)。
  没有显式大气配置时使用并记录SDFormat缺省，不隐式改用CJ内部大气。
  当前只接受WGS84、ENU、heading=0、adiabatic；非法输入拒绝，不夹紧或猜测。
  HIL_SENSOR提供FRD比力/角速度/磁场和气压，GPS含实际传感器杆臂。
  动力学环境真值不含测量噪声；CJ保留标定电机、气动、EOM。
  HIL气压测量沿用四组合SDF的零均值1Pa Gaussian，逐机种子=17041+instance，可复现。
  磁测量每轴Gaussian标准差0.0001Gauss，继承当前Gazebo8/PX4桥的有效幅度；独立随机流。
  当前Gazebo8的磁传感器field_tesla存在单位命名差异，测量噪声不再乘1e4；
  World磁场真值仍按Tesla->Gauss乘1e4。随机种子和实际HIL测量均记录在日志中。
  pressure_alt使用同次带噪压力；不将测量写回EnvBus，不扩建通用噪声平台。
  逐步日志包含动力学环境、HIL_SENSOR量化前测量与实际MAVLink报文字节，初始化日志记录种子。
  HIL_STATE_QUATERNION为真值通道，不替代EKF所需IMU/GPS。
  当前PX4真值加速度解码的mG换算存在既有差异，不能用该通道ax/ay/az做SI数值验收。
  PX4 instance i接收UDP14660+i，CJ绑定14680+i；PWM_MAIN_FUNC1..4=101..104。
  CJ prop1..4依次取controls[0,3,1,2]，CA分配几何只在本次airframe副本中匹配CJ。
  CA_ROTOR0..3_CT统一6.5，KM匹配1313N 13寸桨±0.0355412406；yaw效能约±0.23102，通过PX4的0.05弱效能过滤。
  CT是PX4归一化分配尺度，不写入CJ标定数据；新运行生效，既有运行参数不自动修改。
  CT=6.5的离线真实PX4分配代码验证通过；持续悬停、航线和降落中的航向保持仍需飞行复验。
  CJ模式（KV380+1313）使用THR_MDL_FAC=0.45、MPC_THR_HOVER=.137、MPC_THR_MIN=.06、MC_AIRMODE=1，及经05_51_39.ulg复现与多工况闭环优化后的姿态/角速率/滤波参数（K=0.26/0.72, 滤波60/40/35/6.0Hz）。
  详见电机指令映射.txt，可用probes/run_rate_eval.py复验起降、Offboard角速度阶跃、低油门压力与高速机动。
  EKF磁偏角取同一World磁场，并关闭另一地磁偏角来源，保持HIL量与解释参数一致。

生命周期与证据
  CJ模式使用_local/runs、唯一GZ_PARTITION、逐机配置/rootfs/socket/log，绑定端口前预检。
  只删除受控飞机4个MotorModel与AdvancedLiftDrag，保留吊舱/相机/关节/碰撞/目标。
  stop只操作登记且session/start_ticks/uid/run_token匹配的自有进程，保留日志。
  无参数stop是原全局停止，不用于CJ定向停止。
  _local/environment_probe_v2：真实Gazebo12步环境读取与协议证据（固定响应stub）。
  _local/udp_bootstrap_20261208_151944：真实PX4 instance27 UDP自举与暂停恢复证据（未飞行）。
  _local/entry_step_20261208：既有默认路径保护的完整基准证据。
  _local/model_comparison_20261208T084604269534Z：两组Normal/Linux各201点×75输出，最大绝对误差<6e-13。
  _local/closed_loop/abi2_bootstrap_003：真实CJ+Gazebo+PX4单机未解锁联通12.184s。
  _local/closed_loop/abi2_bootstrap_two_001：双机12.264s共同时间、独立SYSID/端口、5m间隔。
  _local/closed_loop/abi2_flight_002：正常预检、解锁、起飞、5s loiter、降落和自动上锁通过。
  稳定统计段base z=1.7677..1.8645m、最大速度.04714m/s；不作为2.5m定高精度或长航时验收。
  _local/assembly_compatibility：四种真实装配生成/后处理均通过，保护XML逐字节不变。
  _local/closed_loop/abi2_management_two_001：真实双机暂停保持/恢复共同时间、单worker故障检测和定向清理通过。
  本轮验证范围及正式场景边界见集成验证结果.txt。

隔离联调复现
  保留原主场景时，可用probes/run_closed_loop.py在专属partition和instance27/28运行。
  每次--name必须使用未存在的新名称，端口冲突会拒绝，不自动清场。
  正常单机起降：
    python3 -B Tools/simulation/simulink_cj/runtime/probes/run_closed_loop.py --library Tools/simulation/simulink_cj/runtime/_local/build/libcj_plant.so --name flight_check_01 --flight --wall-timeout 180
  双机管理：
    python3 -B Tools/simulation/simulink_cj/runtime/probes/run_closed_loop.py --library Tools/simulation/simulink_cj/runtime/_local/build/libcj_plant.so --name management_check_01 --count 2 --management-check --wall-timeout 120
  --flight使用正常健康门槛及commander命令；--management-check只在双机未解锁模式运行。
  探针保存并按身份清理自己的进程，不调用正式/旧全局stop。
