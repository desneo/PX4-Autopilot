function buses = CJ_DefineBusTypes(projectRoot)
%CJ_DEFINEBUSTYPES 定义CJ动力学的稳定接口总线。
% 环境总线包含25个double，启动初值包含16个double。
% attitude_q_nb按[w x y z]排列，表示机体FRD到NED的主动姿态。

if nargin < 1 || isempty(projectRoot)
    projectRoot = fileparts(mfilename('fullpath'));
end

legacyFile = fullfile(projectRoot, 'config', 'CJ_Export_BusTypes_legacy.mat');
assert(isfile(legacyFile), '缺少输出总线定义文件：%s', legacyFile);
legacy = load(legacyFile, 'slBus1', 'slBus2', 'slBus3', 'slBus4');

CJ_StateBus = legacy.slBus1;
CJ_AtmosphereBus = legacy.slBus2;
CJ_ForceMomentBus = legacy.slBus3;
CJ_RpmBus = legacy.slBus4;

CJ_ExternalEnvironmentBus = makeBus({ ...
    'gravity_ned_mps2', 3; ...
    'wind_ned_mps', 3; ...
    'temperature_K', 1; ...
    'pressure_Pa', 1; ...
    'density_kgpm3', 1; ...
    'speed_of_sound_mps', 1; ...
    'terrain15_m', 15});

CJ_NavigationInitializationBus = makeBus({ ...
    'position_ned_m', 3; ...
    'velocity_body_mps', 3; ...
    'attitude_q_nb', 4; ...
    'body_rates_rps', 3; ...
    'origin_lla', 3});

names = {'CJ_StateBus','CJ_AtmosphereBus','CJ_ForceMomentBus','CJ_RpmBus', ...
    'CJ_ExternalEnvironmentBus','CJ_NavigationInitializationBus'};
values = {CJ_StateBus,CJ_AtmosphereBus,CJ_ForceMomentBus,CJ_RpmBus, ...
    CJ_ExternalEnvironmentBus,CJ_NavigationInitializationBus};
for k = 1:numel(names)
    assignin('base', names{k}, values{k});
end

buses = cell2struct(values, names, 2);
end

function bus = makeBus(spec)
elements(size(spec,1),1) = Simulink.BusElement;
for k = 1:size(spec,1)
    elements(k).Name = spec{k,1};
    elements(k).Dimensions = spec{k,2};
    elements(k).DataType = 'double';
    elements(k).Complexity = 'real';
    elements(k).DimensionsMode = 'Fixed';
    elements(k).Min = [];
    elements(k).Max = [];
    elements(k).Unit = '';
    elements(k).Description = '';
end
bus = Simulink.Bus;
bus.Elements = elements;
end
