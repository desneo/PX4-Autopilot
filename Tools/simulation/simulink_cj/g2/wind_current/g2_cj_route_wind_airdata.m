function g2_cj_route_wind_airdata(mdl)
%G2_CJ_ROUTE_WIND_AIRDATA 将相对空气速度接入当前导出副本的空气数据和气动支路。
% 不修改速度积分状态、根状态输出、地面支撑、电机参数或原始 CJ 库。

assert(strcmp(mdl, 'G2_CJ_Plant_Export') && bdIsLoaded(mdl), ...
    'CJ:Wind:RouteTarget', '只允许修改当前已加载的 G2_CJ_Plant_Export。');
core = [mdl '/CJ_Core'];
eom = [core '/Equation of Motion'];
vm = [core '/Vehicle Model'];
eomSource = [core '/From3'];
assert(strcmp(get_param(core, 'LinkStatus'), 'none'), ...
    'CJ:Wind:RouteLibraryLink', 'CJ_Core 必须为独立导出副本。');
assert(strcmp(get_param(eomSource, 'BlockType'), 'From') && ...
    strcmp(get_param(eomSource, 'GotoTag'), 'EOM'), ...
    'CJ:Wind:VehicleSource', 'Vehicle Model 的原状态来源与已核实结构不符。');
assert(strcmp(get_param([eom '/Goto49'], 'GotoTag'), 'Vwind_b_mps'), ...
    'CJ:Wind:AirVelocityTag', '未找到已有的相对空气速度标签。');

fromNames = {'From17', 'From18', 'From19'};
oldTags = {'u_b_mps', 'v_b_mps', 'w_b_mps'};
airTags = {'CJ_Air_u_mps', 'CJ_Air_v_mps', 'CJ_Air_w_mps'};
consumers = {{'Subsystem6', 1; 'Subsystem7', 1; 'Subsystem8', 1}, ...
             {'Subsystem7', 2; 'Subsystem8', 2}, ...
             {'Subsystem6', 2; 'Subsystem7', 3; 'Subsystem8', 3}};
for k = 1:3
    source = [eom '/' fromNames{k}];
    assert(strcmp(get_param(source, 'BlockType'), 'From') && ...
        any(strcmp(get_param(source, 'GotoTag'), {oldTags{k}, airTags{k}})), ...
        'CJ:Wind:AirDataSource', '空气数据来源 %s 不是预期的速度分量。', source);
    ports = get_param(source, 'PortHandles');
    line = get_param(ports.Outport(1), 'Line');
    assert(line > 0, 'CJ:Wind:AirDataDisconnected', '%s 没有输出连接。', source);
    actual = get_param(line, 'DstPortHandle');
    expected = zeros(size(consumers{k}, 1), 1);
    for j = 1:numel(expected)
        target = get_param([eom '/' consumers{k}{j, 1}], 'PortHandles');
        expected(j) = target.Inport(consumers{k}{j, 2});
    end
    assert(isequal(sort(actual(:)), sort(expected(:))), ...
        'CJ:Wind:AirDataConsumers', '%s 包含未知消费者，停止修改。', source);
end

vmPorts = get_param(vm, 'PortHandles');
sourcePorts = get_param(eomSource, 'PortHandles');
vmLine = get_param(vmPorts.Inport(1), 'Line');
assert(vmLine > 0, 'CJ:Wind:VehicleDisconnected', 'Vehicle Model 没有状态输入。');
vmSourcePort = get_param(vmLine, 'SrcPortHandle');
assignment = [core '/CJ_AeroAirVelocity'];
if getSimulinkBlockHandle(assignment) < 0
    assert(vmSourcePort == sourcePorts.Outport(1), 'CJ:Wind:VehicleUnexpectedSource', ...
        'Vehicle Model 的状态输入不是原 EOM 支路。');
else
    assert(strcmp(get_param(assignment, 'BlockType'), 'BusAssignment'), ...
        'CJ:Wind:ReservedBlock', 'CJ_AeroAirVelocity 名称已被其他模块占用。');
    assignedPorts = get_param(assignment, 'PortHandles');
    assert(vmSourcePort == assignedPorts.Outport(1), ...
        'CJ:Wind:VehicleUnexpectedSource', '私有气动总线未接到 Vehicle Model。');
end

% 本地空气数据通道：只改变 TAS、alpha、beta 的三个输入来源。
[x, y] = freeArea(eom);
airFrom = [eom '/CJ_AirVelocitySource'];
demux = [eom '/CJ_AirVelocityComponents'];
ensureBlock('built-in/From', airFrom, 'From', [x y x+150 y+25], ...
    'GotoTag', 'Vwind_b_mps');
ensureBlock('built-in/Demux', demux, 'Demux', [x+220 y x+225 y+95], ...
    'Outputs', '3');
a = get_param(airFrom, 'PortHandles');
d = get_param(demux, 'PortHandles');
connect(eom, a.Outport(1), d.Inport(1));
for k = 1:3
    goto = [eom '/' airTags{k}];
    row = y + (k-1)*40;
    ensureBlock('built-in/Goto', goto, 'Goto', [x+310 row x+470 row+25], ...
        'GotoTag', airTags{k}, 'TagVisibility', 'local');
    p = get_param(goto, 'PortHandles');
    connect(eom, d.Outport(k), p.Inport(1));
    set_param([eom '/' fromNames{k}], 'GotoTag', airTags{k});
end

% 气动私有总线：仅覆盖送给机体和旋翼的速度，根 state 继续保留真实地速。
[x, y] = freeArea(core);
selector = [core '/CJ_AeroRelativeVelocity'];
splitter = [core '/CJ_AeroVelocityComponents'];
ensureBlock('built-in/BusSelector', selector, 'BusSelector', [x y x+100 y+50], ...
    'OutputSignals', 'WindB_vec', 'OutputAsBus', 'off');
ensureBlock('built-in/Demux', splitter, 'Demux', [x+180 y x+185 y+90], ...
    'Outputs', '3');
ensureBlock('built-in/BusAssignment', assignment, 'BusAssignment', ...
    [x+300 y x+490 y+130], 'AssignedSignals', 'u_b_mps,v_b_mps,w_b_mps');
s = get_param(selector, 'PortHandles');
d = get_param(splitter, 'PortHandles');
b = get_param(assignment, 'PortHandles');
assert(numel(b.Inport) == 4, 'CJ:Wind:BusAssignmentPorts', ...
    '气动私有总线应有一个基础总线和三个速度分量输入。');
if vmSourcePort == sourcePorts.Outport(1)
    delete_line(core, sourcePorts.Outport(1), vmPorts.Inport(1));
end
connect(core, sourcePorts.Outport(1), b.Inport(1));
connect(core, sourcePorts.Outport(1), s.Inport(1));
connect(core, s.Outport(1), d.Inport(1));
for k = 1:3
    connect(core, d.Outport(k), b.Inport(k+1));
end
connect(core, b.Outport(1), vmPorts.Inport(1));
fprintf('空气数据和 Vehicle Model 气流输入已接到 Vb-DCM_n2b*wind_ned。\n');
fprintf('根状态速度、位置积分、地面支撑及 CJ 电机参数保持原有含义。\n');
end

function ensureBlock(library, path, type, position, varargin)
if getSimulinkBlockHandle(path) < 0
    add_block(library, path, 'Position', position, varargin{:});
else
    assert(strcmp(get_param(path, 'BlockType'), type), 'CJ:Wind:ReservedBlock', ...
        '新增风连接模块名称已被其他类型占用：%s。', path);
    set_param(path, varargin{:});
end
end

function connect(system, source, destination)
line = get_param(destination, 'Line');
if line < 0
    add_line(system, source, destination, 'autorouting', 'on');
else
    assert(get_param(line, 'SrcPortHandle') == source, 'CJ:Wind:UnexpectedConnection', ...
        '风连接目标端口已由其他来源驱动。');
end
end

function [x, y] = freeArea(system)
blocks = find_system(system, 'SearchDepth', 1, 'Type', 'Block');
positions = zeros(numel(blocks), 4);
for k = 1:numel(blocks)
    positions(k, :) = get_param(blocks{k}, 'Position');
end
x = max(positions(:, 3)) + 120;
y = min(positions(:, 2));
end
