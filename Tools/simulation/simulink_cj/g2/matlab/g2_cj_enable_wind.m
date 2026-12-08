function handoffZip = g2_cj_enable_wind()
%G2_CJ_ENABLE_WIND 在当前同名 CJ 导出模型直接增加 NED 风输入并生成验证包。
% 修改并保存当前 G2_CJ_Plant_Export，不创建备份或另一个模型版本。
% 不调用 Init_CJ，不修改 Model_CJ、library、PX4 或 Gazebo 源码。

mdl = 'G2_CJ_Plant_Export';
core = [mdl '/CJ_Core'];
windBlock = [core '/WindDist'];
rootWind = [mdl '/wind_ned'];
eom = [core '/Equation of Motion'];
scriptDir = fileparts(mfilename('fullpath'));

assert(bdIsLoaded(mdl), 'CJ:Wind:ModelNotLoaded', ...
    '请保持已初始化的 %s 已加载；本函数不会清空或重新初始化工作区。', mdl);
assert(strcmp(get_param(mdl, 'SimulationStatus'), 'stopped') && ...
    strcmp(get_param(mdl, 'FastRestart'), 'off'), 'CJ:Wind:ModelBusy', ...
    '导出模型须已停止，且 Fast Restart 为 off。');
assert(strcmp(get_param(mdl, 'BlockDiagramType'), 'model'), ...
    'CJ:Wind:NotModel', '目标须为导出模型，不能是库。');
assert(getSimulinkBlockHandle(core) > 0 && ...
    getSimulinkBlockHandle(windBlock) > 0 && getSimulinkBlockHandle(eom) > 0, ...
    'CJ:Wind:CoreMissing', '当前导出模型缺少预期的 CJ_Core、WindDist 或运动方程模块。');
assert(strcmp(get_param(core, 'LinkStatus'), 'none'), ...
    'CJ:Wind:LibraryLink', 'CJ_Core 仍链接用户库，请先核实已交付导出模型的来源。');
modelFile = get_param(mdl, 'FileName');
[~, modelName, extension] = fileparts(modelFile);
assert(strcmp(modelName, mdl) && strcmpi(extension, '.slx'), ...
    'CJ:Wind:ModelFile', '当前目标必须是已保存的 G2_CJ_Plant_Export.slx。');
assert(strcmp(get_param(mdl, 'Solver'), 'ode4') && ...
    strcmp(get_param(mdl, 'SolverType'), 'Fixed-step') && ...
    abs(str2double(get_param(mdl, 'FixedStep')) - 0.001) < 1e-12, ...
    'CJ:Wind:Solver', '保持既有 ode4、Fixed-step、1 ms 求解设置。');
assert(isfile(fullfile(scriptDir, 'g2_reference_input.csv')) && ...
    isfile(fullfile(scriptDir, 'g2_wind_input.csv')), ...
    'CJ:Wind:InputMissing', '请将两个输入 CSV 与本函数放在同一目录。');
assert(strcmpi(which('g2_cj_export_reference'), ...
    fullfile(scriptDir, 'g2_cj_export_reference.m')), ...
    'CJ:Wind:HelperPath', '请把本次脚本目录加入路径首位，使用同目录的基准函数。');
assert(strcmpi(which('g2_cj_route_wind_airdata'), ...
    fullfile(scriptDir, 'g2_cj_route_wind_airdata.m')), ...
    'CJ:Wind:HelperPath', '请使用同目录的风气流连接函数。');

rootInputs = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'Inport');
expectedRoot = {'motor1', 'motor2', 'motor3', 'motor4', 'terrain'};
for k = 1:numel(expectedRoot)
    path = [mdl '/' expectedRoot{k}];
    assert(getSimulinkBlockHandle(path) > 0 && ...
        strcmp(get_param(path, 'BlockType'), 'Inport') && ...
        str2double(get_param(path, 'Port')) == k, ...
        'CJ:Wind:RootPorts', '既有输入 %s 的类型或端口编号不符。', path);
end
hasRootWind = getSimulinkBlockHandle(rootWind) > 0;
assert(numel(rootInputs) == 5 + double(hasRootWind), ...
    'CJ:Wind:UnexpectedRootPort', '存在预期之外的根输入，请先核对接口。');
if hasRootWind
    assert(strcmp(get_param(rootWind, 'BlockType'), 'Inport') && ...
        str2double(get_param(rootWind, 'Port')) == 6, ...
        'CJ:Wind:RootWindPort', 'wind_ned 必须是第 6 个根输入。');
end

windType = get_param(windBlock, 'BlockType');
assert(any(strcmp(windType, {'Constant', 'Inport'})), ...
    'CJ:Wind:UnexpectedWindBlock', 'WindDist 必须是固定风常量或已接入的风输入。');
coreInputs = find_system(core, 'SearchDepth', 1, 'BlockType', 'Inport');
if strcmp(windType, 'Constant')
    assert(numel(coreInputs) == 2, 'CJ:Wind:CorePorts', ...
        '固定风版本的 CJ_Core 应有两个输入。');
else
    assert(numel(coreInputs) == 3 && str2double(get_param(windBlock, 'Port')) == 3, ...
        'CJ:Wind:CorePorts', '带风 CJ_Core 的 WindDist 应是第 3 个输入。');
end

% 检查原风信号确实只进入运动方程的第 3 口，避免误改其他动力学连接。
ports = get_param(windBlock, 'PortHandles');
windLine = get_param(ports.Outport(1), 'Line');
assert(windLine > 0, 'CJ:Wind:WindDisconnected', 'WindDist 输出没有连接。');
destinations = get_param(windLine, 'DstPortHandle');
eomPorts = get_param(eom, 'PortHandles');
assert(numel(eomPorts.Inport) >= 3 && numel(destinations) == 1 && ...
    destinations(1) == eomPorts.Inport(3), ...
    'CJ:Wind:WindDestination', 'WindDist 的现有去向与已核实的运动方程风口不符。');

if strcmp(windType, 'Constant')
    position = get_param(windBlock, 'Position');
    delete_line(windLine);
    delete_block(windBlock);
    add_block('built-in/Inport', windBlock, 'Port', '3', ...
        'PortDimensions', '3', 'OutDataTypeStr', 'double', 'Position', position);
    newPorts = get_param(windBlock, 'PortHandles');
    add_line(core, newPorts.Outport(1), destinations(1), 'autorouting', 'on');
end
set_param(windBlock, 'PortDimensions', '3', 'OutDataTypeStr', 'double');

if ~hasRootWind
    add_block('built-in/Inport', rootWind, 'Port', '6', ...
        'PortDimensions', '3', 'OutDataTypeStr', 'double', ...
        'SampleTime', '0.001', 'Interpolate', 'off', 'Position', [45 400 95 420]);
end
set_param(rootWind, 'PortDimensions', '3', 'OutDataTypeStr', 'double', ...
    'SampleTime', '0.001', 'Interpolate', 'off');
corePorts = get_param(core, 'PortHandles');
assert(numel(corePorts.Inport) == 3, 'CJ:Wind:CorePortCreation', ...
    'CJ_Core 第 3 个输入口没有正确建立。');
rootPorts = get_param(rootWind, 'PortHandles');
inputLine = get_param(corePorts.Inport(3), 'Line');
if inputLine < 0
    inputLine = add_line(mdl, rootPorts.Outport(1), corePorts.Inport(3), ...
        'autorouting', 'on');
else
    assert(get_param(inputLine, 'SrcPortHandle') == rootPorts.Outport(1), ...
        'CJ:Wind:UnexpectedSource', 'CJ_Core 风口已被其他信号连接。');
end
set_param(inputLine, 'Name', 'wind_ned');

g2_cj_route_wind_airdata(mdl);
set_param(mdl, 'SimulationCommand', 'update');
save_system(mdl);
fprintf('已直接更新当前模型：%s\n', modelFile);
fprintf('第 6 个根输入 wind_ned = [北向, 东向, 向下]，单位 m/s。\n');
fprintf('风已接入空气数据及气动速度支路；电机标定、气动系数和内部大气模型保留。\n');
handoffZip = g2_cj_export_reference;
end
