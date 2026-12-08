% CJ 核心动力学的独立导出接口原型。
% 只在内存中新建模型并更新，不保存模型，不启动仿真或代码生成。
% 不修改 Model_CJ、library 或任何 PX4/Gazebo 项目源码。

g2_export_model = 'G2_CJ_Plant_Export';
g2_core_source = 'Model_CJ/Aerodynamic_CJ';

assert(bdIsLoaded('Model_CJ'), ...
    '请先初始化 CJ 并打开 Model_CJ，再执行本脚本。');
assert(~bdIsLoaded(g2_export_model), ...
    'G2_CJ_Plant_Export 已打开。为保护已有内容，本脚本不覆盖它。');
assert(evalin('base', 'exist(''Motordata'', ''var'') == 1'), ...
    '当前工作区缺少 Motordata，请先完成已确认的 CJ 初始化。');
assert(evalin('base', 'exist(''Geom'', ''var'') == 1'), ...
    '当前工作区缺少 Geom，请先完成 CJ 初始化。');
assert(evalin('base', 'exist(''TRIM_MODE'', ''var'') == 1 && TRIM_MODE == 0'), ...
    '独立动力学接口要求已初始化，且 TRIM_MODE 为 0。');

% 从已经能正常更新的原模型获取各输出的总线定义。
% 顶层输出采用明确的结构类型，保留状态中的矩阵、向量和标量形状。
% 不传文件名，总线对象只创建在当前工作区中。
g2_bus_sources = {[g2_core_source '/EOM'], [g2_core_source '/ATM'], ...
    [g2_core_source '/FM_b'], [g2_core_source '/RPM']};
g2_output_bus_info = Simulink.Bus.createObject('Model_CJ', g2_bus_sources);

new_system(g2_export_model);
add_block(g2_core_source, [g2_export_model '/CJ_Core'], ...
    'Position', [340 90 580 420]);

% 四个根输入明确使用 CJ 原有的 pwm1～pwm4 名称组成虚拟总线。
% 这些输入接 CJ 核心，绕过 Model_CJ 外层的 CS_CJ。
add_block('built-in/BusCreator', [g2_export_model '/MotorInputs'], ...
    'Inputs', '4', 'Position', [240 105 245 275]);

for g2_k = 1:4
    g2_input_name = sprintf('motor%d', g2_k);
    g2_y = 95 + (g2_k - 1) * 55;
    add_block('built-in/Inport', [g2_export_model '/' g2_input_name], ...
        'Port', num2str(g2_k), ...
        'PortDimensions', '1', 'OutDataTypeStr', 'double', ...
        'Position', [45 g2_y 75 g2_y + 20]);
    g2_line = add_line(g2_export_model, [g2_input_name '/1'], ...
        sprintf('MotorInputs/%d', g2_k), 'autorouting', 'on');
    set_param(g2_line, 'Name', sprintf('pwm%d', g2_k));
end
add_line(g2_export_model, 'MotorInputs/1', 'CJ_Core/1', ...
    'autorouting', 'on');

% 地形保持 CJ 原有的 15 元素接口，具体字段含义后续随契约冻结。
add_block('built-in/Inport', [g2_export_model '/terrain'], ...
    'Port', '5', 'PortDimensions', '15', 'OutDataTypeStr', 'double', ...
    'Position', [45 355 75 375]);
add_line(g2_export_model, 'terrain/1', 'CJ_Core/2', ...
    'autorouting', 'on');

% 只暴露动力学原生输出；不接历史显示或外部平台封装。
g2_output_names = {'state', 'atmosphere', 'force_moment', 'rpm'};
g2_core_ports = [1 2 5 6];
for g2_k = 1:numel(g2_output_names)
    g2_y = 95 + (g2_k - 1) * 75;
    add_block('built-in/Outport', ...
        [g2_export_model '/' g2_output_names{g2_k}], ...
        'Port', num2str(g2_k), ...
        'OutDataTypeStr', ['Bus: ' g2_output_bus_info(g2_k).busName], ...
        'BusOutputAsStruct', 'on', ...
        'Position', [755 g2_y 785 g2_y + 20]);
    add_line(g2_export_model, sprintf('CJ_Core/%d', g2_core_ports(g2_k)), ...
        [g2_output_names{g2_k} '/1'], 'autorouting', 'on');
end

% 核心其余输出保留内部实现，但不进入新的外部接口。
g2_unused_ports = [3 4 7 8];
for g2_k = 1:numel(g2_unused_ports)
    g2_y = 440 + (g2_k - 1) * 35;
    g2_term_name = sprintf('Unused%d', g2_unused_ports(g2_k));
    add_block('built-in/Terminator', [g2_export_model '/' g2_term_name], ...
        'Position', [640 g2_y 660 g2_y + 20]);
    add_line(g2_export_model, sprintf('CJ_Core/%d', g2_unused_ports(g2_k)), ...
        [g2_term_name '/1'], 'autorouting', 'on');
end

% 1 ms 仅用于当前接口更新检查，最终导出步长另行确认。
set_param(g2_export_model, 'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', 'FixedStep', '0.001', ...
    'StartTime', '0', 'StopTime', '1');
open_system(g2_export_model);
set_param(g2_export_model, 'SimulationCommand', 'update');

fprintf('\nCJ 独立动力学接口更新完成。\n');
fprintf('输入：motor1、motor2、motor3、motor4、terrain。\n');
fprintf('输出：state、atmosphere、force_moment、rpm。\n');
fprintf('未执行仿真、保存模型或生成代码。\n');
