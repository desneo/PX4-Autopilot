# 项目工作索引

- CJ / Simulink 集成的代码范围、仓库边界和基线见 [代码范围](scenarios/02_rocket_two_axis_pod/docs/simulink-sim/代码范围.txt)。
- 此项工作的 PX4 与相邻 Gazebo 资产仓均使用 `simulink-sim` 分支；修改、构建或测试前运行 `python3 -B Tools/simulation/simulink_cj/check_workspace.py`。
- 模型、生成代码、验证工具及独立输出目录见 [集成目录说明](Tools/simulation/simulink_cj/README.txt)。
- 基础资产修改同时遵守资产仓自身的 `AGENTS.md`；新分支不替代具体修改范围的确认。
