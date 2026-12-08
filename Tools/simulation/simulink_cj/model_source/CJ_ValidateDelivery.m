function CJ_ValidateDelivery()
%CJ_VALIDATEDELIVERY 对交付模型、共享链接、生成接口和参考 CSV 做只读验证。

projectRoot = fileparts(mfilename('fullpath'));
addpath(projectRoot, fullfile(projectRoot,'library'));
initFile = strrep(fullfile(projectRoot,'Init_CJ.m'),'''','''''');
evalin('base',sprintf('run(''%s'');',initFile));
CJ_DefineBusTypes(projectRoot);

load_system(fullfile(projectRoot,'library','library.slx'));
load_system(fullfile(projectRoot,'CJ_Gazebo_Plant.slx'));
load_system(fullfile(projectRoot,'Model_CJ.slx'));
set_param('CJ_Gazebo_Plant','SimulationCommand','update');
set_param('Model_CJ','SimulationCommand','update');

assertLink('CJ_Gazebo_Plant/CJ_PlantCore','library/CJ_PlantCore');
assertLink('Model_CJ/Aerodynamic_CJ','library/Aerodynamic_CJ');
assertLink('Model_CJ/Aerodynamic_CJ/CJ_PlantCore','library/CJ_PlantCore');
legacy=find_system('library','SearchDepth',1,'Regexp','on','Name','.*Legacy.*');
assert(isempty(legacy),'library 中仍存在 Legacy 完整动力学副本。');

expectedInputs={'motor1','motor2','motor3','motor4','environment','nav_init'};
expectedOutputs={'state','atmosphere','force_moment','rpm'};
assertRootPorts('CJ_Gazebo_Plant','Inport',expectedInputs);
assertRootPorts('CJ_Gazebo_Plant','Outport',expectedOutputs);

codeRoot=fullfile(projectRoot,'generated','linux_ert','code', ...
    'CJ_Gazebo_Plant_ert_rtw');
source=fileread(fullfile(codeRoot,'CJ_Gazebo_Plant.c'));
header=fileread(fullfile(codeRoot,'CJ_Gazebo_Plant.h'));
types=fileread(fullfile(codeRoot,'CJ_Gazebo_Plant_types.h'));
assert(isfile(fullfile(codeRoot,'rtw_continuous.h')) && ...
    isfile(fullfile(codeRoot,'rtw_solver.h')), ...
    '生成目录缺少连续求解器 runtime header。');
required={ ...
    'CJ_Gazebo_Plant_initialize','CJ_Gazebo_Plant_output', ...
    'CJ_Gazebo_Plant_update','CJ_Gazebo_Plant_terminate', ...
    'nav_init.attitude_q_nb','nav_init.position_ned_m', ...
    'nav_init.velocity_body_mps','nav_init.body_rates_rps', ...
    'nav_init.origin_lla','environment.gravity_ned_mps2', ...
    'environment.wind_ned_mps','environment.density_kgpm3', ...
    'environment.speed_of_sound_mps','environment.temperature_K', ...
    'environment.pressure_Pa','environment.terrain15_m'};
allText=[source header types];
for k=1:numel(required)
    assert(contains(allText,required{k}),'生成代码缺少 %s。',required{k});
end
assert(~contains(allText,'CalcAtmosCOESA') && ~contains(allText,'WGS84'), ...
    '平台生成代码仍包含内部 COESA/WGS84 回退。');

referenceRoot=fullfile(projectRoot,'reference');
assertCsv(fullfile(referenceRoot,'nominal_input.csv'),201,30);
assertCsv(fullfile(referenceRoot,'wind_low_density_input.csv'),201,30);
assertCsv(fullfile(referenceRoot,'nav_init.csv'),1,16);
assertCsv(fullfile(referenceRoot,'nominal_normal_output.csv'),201,76);
assertCsv(fullfile(referenceRoot,'wind_low_density_normal_output.csv'),201,76);
navCheck=readtable(fullfile(referenceRoot,'nav_initialization_check.csv'), ...
    'VariableNamingRule','preserve');
errorColumns=endsWith(navCheck.Properties.VariableNames,'_error');
assert(height(navCheck)==2 && all(table2array(navCheck(:,errorColumns))<1e-12,'all'), ...
    '非单位四元数 NavInit 检查未通过。');

fprintf(['CJ delivery validation passed:\n' ...
    '  models: update OK\n' ...
    '  canonical links: resolved\n' ...
    '  generated C: environment/nav/output-update OK\n' ...
    '  reference CSV: 201 samples, finite, 75 outputs\n']);
end

function assertLink(path,reference)
assert(strcmp(get_param(path,'ReferenceBlock'),reference), ...
    '%s ReferenceBlock 不正确。',path);
assert(strcmp(get_param(path,'LinkStatus'),'resolved'), ...
    '%s LinkStatus 未解析。',path);
end

function assertRootPorts(model,blockType,expectedNames)
blocks=find_system(model,'SearchDepth',1,'BlockType',blockType);
ports=zeros(size(blocks));
for k=1:numel(blocks), ports(k)=str2double(get_param(blocks{k},'Port')); end
[~,order]=sort(ports);
actual=cellfun(@(p)get_param(p,'Name'),blocks(order),'UniformOutput',false);
assert(isequal(actual(:)',expectedNames), ...
    '%s 根端口名称/顺序不正确。',blockType);
end

function assertCsv(fileName,expectedRows,expectedColumns)
tableData=readtable(fileName,'VariableNamingRule','preserve');
assert(height(tableData)==expectedRows && width(tableData)==expectedColumns, ...
    '%s 行列数不正确。',fileName);
numericData=table2array(tableData);
assert(all(isfinite(numericData),'all'),'%s 包含 NaN/Inf。',fileName);
end
