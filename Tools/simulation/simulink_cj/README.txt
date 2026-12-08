CJ / Simulink 集成目录

工作区
  PX4 和相邻 px4-gazebo-assets 均使用 simulink-sim 分支。
  修改、构建和测试前运行：
    python3 -B Tools/simulation/simulink_cj/check_workspace.py
  该检查只核对分支及记录版本，允许开发期有未提交修改。
  私有 ACCELERATION 运动学基座与独立验证入口已实现，见 kinematic/README.txt。
  CJ 独立进程按Gazebo请求逐步调用生产.so；真实PX4 UDP单机/双机联通已完成。
  正式场景 start/stop 已提供 --simulink true|false 开关，省略为 false。
  true先做ABI2模型预检，缺失或不匹配时在任何运行副作用前拒绝。
  启停使用独立run和登记式定向清理，绝不调用原全局停止。
  参数规则、默认全局停止语义及支持边界见 runtime/README.txt。
  GUI范围已收口，正式接口与验收约束见scenarios/02_rocket_two_axis_pod/docs/simulink-sim/正式场景接入计划.txt。

目录及入口
  model_source/：当前CJ可编辑完整工程、共享核心、平台入口及配套数据。
    包含原工程附带的 CJ_RflySim 源文件作为参考；当前构建不使用该目录。
    Init_CJ.m定位工程自身目录并加载数据/总线；CJ_ExportLinuxCode生成Linux C代码。
    Model_CJ保留CS_CJ调试；CJ_Gazebo_Plant接四电机/外部环境/NavInit，均引用library/CJ_PlantCore。
  g2/wind_current/G2_CJ_Plant_Export.slx：带风1.5验证基准。
  g2/wind_current/CJ_Export_BusTypes.mat：配套总线类型。
  g2/wind_code/：G2验证库生成代码；正式库编译model_source/generated/linux_ert/code中的新平台代码。
  g2/cj_g2_adapter.c：独立动态库接口。
  g2/matlab/：MATLAB 导出与风输入检查工具。
  g2/compare_wind.py：当前导出模型两组 Normal/Linux 对照及零风数值回归。
  g2/packaged_code、split_code、handoff、wind_handoff：保留的验证输入，
    不作为当前默认生成代码；部分比较工具需要其类型或参数基准。
  g2/results/：固化数值基准和既有结果，新的验证输出不写入此目录。
  g3/：独立 Gazebo raw 驱动探针、夹具和分析工具。
  g3/fixture/aircraft.sdf、g3/assets/：独立试验使用的装配及网格，
    不依赖正在运行场景或 /tmp 中的生成模型。
  kinematic/：私有物理后端、状态桥、driver 与独立场景验证。
    构建、CSV/CJ进程输入、GUI定位及物理边界见kinematic/README.txt。
  runtime/：正式模式的环境采集、world后处理、实时模型、UDP/HIL、启动与定向停止。
    统一模型及Linux生成代码已交付，真实CJ单机/双机联通、隔离场景单机正常起降通过。
  evidence/：G3 原始数据、报告、源快照，以及集成验证清单。
  inventory_project.py：重新生成完整仓库、子模块和外部来源清单。

G2验证库的复现（从 PX4 仓库根目录执行）
  cmake -S Tools/simulation/simulink_cj/g2 -B Tools/simulation/simulink_cj/g2/build_wind -DCMAKE_BUILD_TYPE=Release
  cmake --build Tools/simulation/simulink_cj/g2/build_wind -j2
  python3 -B Tools/simulation/simulink_cj/g2/compare_wind.py
  新结果位于 g2/_local/results/wind_comparison/。
  G3 命令及限制见 g3/README.txt。

产物与运行保护
  g2/build*、g2/_local、g3/build、g3/build_gimbal、g3/runs、kinematic/_local
    仅存放本地新产物。
  它们不复用旧 /home/aeroarx/lyh/CJ_G2_Results 或 CJ_G3_Results 的构建目录。
  G3 吊舱插件使用专属构建目录，不覆盖资产仓源目录内的 controller/build。
  既有 evidence 和数值基准不覆盖，新运行使用新名称及独立 partition。
  Git 分支不隔离端口、正在运行的进程或系统库；正式场景省略开关或指定 false
    仍使用原共享运行目录与全局进程规则，不用于并行启动隔离试验。
  无参数 stop.sh 及 --simulink false 仍执行原有全局停止，不能用作 CJ 定向停止。
  --simulink true 只按正式进程登记定向停止；无登记时报错，不搜索并停止原场景。
  不修改或替换系统安装的 Gazebo/DART 库，不停止现有主场景。

MATLAB 工作方式
  模型编辑/全量复制以model_source为依据，入口及统一导出见该目录CJ项目说明.txt。
  Windows MATLAB 所在的 D:\Project\CJ 不会因 Linux 切分支而自动进入 Git。
  新模型或生成代码交回model_source并核对来源后，用runtime/CMakeLists.txt构建生产ABI2。
  独立运动学基座的合成轨迹与 CSV 回放不需要 MATLAB。

范围和完整文件清单
  scenarios/02_rocket_two_axis_pod/docs/simulink-sim/代码范围.txt
  scenarios/02_rocket_two_axis_pod/docs/simulink-sim/外部文件导入映射.json
