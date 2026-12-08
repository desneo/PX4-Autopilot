正式场景 Simulink 入口

当前状态
  正式场景已提供开关解析和独立占位入口；正式 CJ 仿真链路尚未就绪。
  true 当前不能启动完整仿真，也不能执行正式 CJ 定向停止。
  本入口尚未接通 PX4 UDP，不修改 SDF、ROMFS、飞控或 CJ 模型。
  kinematic/ 保留独立运动学验证能力，使用说明见 ../kinematic/README.txt。
  独立验证的通过结果不表示本正式入口已接通或 PX4 闭环已完成。

参数合同
  以下命令均从 PX4 仓库根目录执行：
    bash scenarios/02_rocket_two_axis_pod/start.sh --simulink true
    bash scenarios/02_rocket_two_axis_pod/stop.sh --simulink true
  两个脚本都支持 --simulink true|false 和 --simulink=true|false。
  省略为 false，显式 false 保留原有启动和停止规则。
  值严格区分大小写，只允许小写 true、false；不接受数字、其他大小写或缺失值。
  每条命令最多指定一次，包括混合两种语法重复指定的情况；非法参数会报错退出。

true 启动入口
  向 stderr 明确提示“正式链路尚未就绪”，退出码为 1。
  不检查 CJ 动态库，不启动任何仿真或 worker，也不清理进程。
  不应将这个错误退出理解为仿真已经启动或自动回退至原 Gazebo 流程。

true 停止入口
  同样向 stderr 提示“正式链路尚未就绪”，退出码为 1。
  当前没有正式 CJ 进程登记机制，因此不读取 PID、不发送信号，也不清理进程。
  该入口不报告“已经停止”，不能将它当作已实现的定向停止能力。

默认与 false 的停止语义
    bash scenarios/02_rocket_two_axis_pod/stop.sh
    bash scenarios/02_rocket_two_axis_pod/stop.sh --simulink=false
  上述命令保留原有全局停止：读取原场景 PID 文件，并按全局进程搜索停止
  PX4 SITL、Gazebo 和吊舱场景进程，不能据此只停止某一架 CJ 或某次独立验证。
  独立 kinematic 验证由自身运行入口管理其进程组；不要用正式场景的无参数
  stop.sh 代替独立运行的进程管理。

实现边界
  当前只提供开关和默认保护，不检查 CJ 库兼容性、不部署传感器反馈或执行器映射，
  也不提供多机时钟协调、环境查询及正式 PX4 锁步闭环。
  正式链路的后续步骤由场景接入计划说明；本文件仅描述当前入口的实际行为。

验证记录
  开关及默认保护验证结果见入口验证结果.txt；当前38项回归通过，无跳过。
