function CJ_GenerateReferenceData(outputRoot)
%CJ_GENERATEREFERENCEDATA 生成平台模型 Normal 模式短工况参考 CSV。
% 两个工况均使用常量电机、环境和导航初始化输入，采样间隔 1 ms，
% 输出顺序严格保持 state(61)+atmosphere(4)+force_moment(6)+rpm(4)。

projectRoot = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(outputRoot)
    outputRoot = fullfile(projectRoot, 'reference');
end
if ~isfolder(outputRoot), mkdir(outputRoot); end

addpath(projectRoot, fullfile(projectRoot, 'library'));
initFile = strrep(fullfile(projectRoot, 'Init_CJ.m'), '''', '''''');
evalin('base', sprintf('run(''%s'');', initFile));
CJ_DefineBusTypes(projectRoot);

mdl = 'CJ_Gazebo_Plant';
modelFile = fullfile(projectRoot, [mdl '.slx']);
if bdIsLoaded(mdl)
    loadedFile = char(java.io.File(get_param(mdl, 'FileName')).getCanonicalPath());
    expectedFile = char(java.io.File(modelFile).getCanonicalPath());
    assert(strcmpi(loadedFile, expectedFile) && strcmp(get_param(mdl,'Dirty'),'off'), ...
        '已加载冲突或未保存的 CJ_Gazebo_Plant；不会覆盖该内存模型。');
else
    load_system(modelFile);
end
set_param(mdl, 'SimulationCommand', 'update');
template = createInputDataset(mdl, 'UpdateDiagram', false);

t = (0:0.001:0.2)';
nav.position_ned_m = [0 0 -10];
nav.velocity_body_mps = [0 0 0];
nav.attitude_q_nb = [1 0 0 0];
nav.body_rates_rps = [0 0 0];
nav.origin_lla = [40.1540302 116.2593683 50];

cases(1).name = 'nominal';
cases(1).motor = [0.08 0.08 0.08 0.08];
cases(1).gravity = [0 0 9.80665];
cases(1).wind = [0 0 0];
cases(1).temperature = 288.15;
cases(1).pressure = 101325;
cases(1).density = 1.225;
cases(1).sound = 340.294;
cases(1).terrain = zeros(1,15);

cases(2).name = 'wind_low_density';
cases(2).motor = [0.08 0.08 0.08 0.08];
cases(2).gravity = [0 0 9.79];
cases(2).wind = [5 -2 1];
cases(2).temperature = 270;
cases(2).pressure = 80000;
cases(2).density = 0.95;
cases(2).sound = 329;
cases(2).terrain = zeros(1,15);

writeNavCsv(fullfile(outputRoot, 'nav_init.csv'), nav);
for caseIndex = 1:numel(cases)
    c = cases(caseIndex);
    ds = template;
    for motorIndex = 1:4
        ds{motorIndex} = timeseries( ...
            repmat(c.motor(motorIndex), numel(t), 1), t);
    end

    env = ds{5};
    env.gravity_ned_mps2 = vectorTimeseries(c.gravity, t);
    env.wind_ned_mps = vectorTimeseries(c.wind, t);
    env.temperature_K = scalarTimeseries(c.temperature, t);
    env.pressure_Pa = scalarTimeseries(c.pressure, t);
    env.density_kgpm3 = scalarTimeseries(c.density, t);
    env.speed_of_sound_mps = scalarTimeseries(c.sound, t);
    env.terrain15_m = vectorTimeseries(c.terrain, t);
    ds{5} = env;

    navSignal = ds{6};
    navFields = fieldnames(nav);
    for k = 1:numel(navFields)
        navSignal.(navFields{k}) = vectorTimeseries(nav.(navFields{k}), t);
    end
    ds{6} = navSignal;

    inputTable = buildInputTable(t, c);
    writetable(inputTable, fullfile(outputRoot, [c.name '_input.csv']));

    simIn = Simulink.SimulationInput(mdl);
    simIn = simIn.setExternalInput(ds);
    simIn = simIn.setModelParameter( ...
        'StopTime', num2str(t(end), '%.15g'), ...
        'SaveOutput', 'on', 'OutputSaveName', 'yout', ...
        'SaveFormat', 'Dataset', 'SaveTime', 'on', ...
        'TimeSaveName', 'tout', 'SignalLogging', 'off');
    simOut = sim(simIn);
    outputTable = buildOutputTable(simOut.yout, simOut.tout);
    writetable(outputTable, fullfile(outputRoot, [c.name '_normal_output.csv']));
end

fprintf('Normal reference CSV files generated under: %s\n', outputRoot);
end

function ts = scalarTimeseries(value, time)
ts = timeseries(repmat(value, numel(time), 1), time);
end

function ts = vectorTimeseries(value, time)
value = reshape(value, 1, []);
ts = timeseries(repmat(value, numel(time), 1), time);
end

function tableOut = buildInputTable(time, c)
values = time;
names = {'time'};
for k = 1:4
    values(:,end+1) = c.motor(k); %#ok<AGROW>
    names{end+1} = sprintf('motor%d',k); %#ok<AGROW>
end
[values,names] = appendVector(values,names,'environment.gravity_ned_mps2',c.gravity,time);
[values,names] = appendVector(values,names,'environment.wind_ned_mps',c.wind,time);
[values,names] = appendScalar(values,names,'environment.temperature_K',c.temperature,time);
[values,names] = appendScalar(values,names,'environment.pressure_Pa',c.pressure,time);
[values,names] = appendScalar(values,names,'environment.density_kgpm3',c.density,time);
[values,names] = appendScalar(values,names,'environment.speed_of_sound_mps',c.sound,time);
[values,names] = appendVector(values,names,'environment.terrain15_m',c.terrain,time);
tableOut = array2table(values,'VariableNames',names);
end

function [values,names] = appendScalar(values,names,name,value,time)
values(:,end+1) = repmat(value,numel(time),1);
names{end+1} = name;
end

function [values,names] = appendVector(values,names,name,value,time)
value = reshape(value,1,[]);
for k=1:numel(value)
    values(:,end+1) = repmat(value(k),numel(time),1); %#ok<AGROW>
    names{end+1} = sprintf('%s[%d]',name,k); %#ok<AGROW>
end
end

function writeNavCsv(fileName, nav)
values = [];
names = {};
fields = {'position_ned_m','velocity_body_mps','attitude_q_nb', ...
    'body_rates_rps','origin_lla'};
for fieldIndex=1:numel(fields)
    value=reshape(nav.(fields{fieldIndex}),1,[]);
    for k=1:numel(value)
        values(end+1)=value(k); %#ok<AGROW>
        names{end+1}=sprintf('nav_init.%s[%d]',fields{fieldIndex},k); %#ok<AGROW>
    end
end
writetable(array2table(values,'VariableNames',names),fileName);
end

function tableOut = buildOutputTable(dataset, time)
time = time(:);
values = time;
names = {'time'};

stateNames = {'u_b_dot','v_b_dot','w_b_dot','p_b_dot','q_b_dot','r_b_dot', ...
    'phi_dot','theta_dot','psi_dot','x_n_dot','y_n_dot','z_n_dot', ...
    'u_b_mps','v_b_mps','w_b_mps','p_b_rps','q_b_rps','r_b_rps', ...
    'phi_rad','theta_rad','psi_rad','phi_deg','theta_deg','psi_deg', ...
    'x_n_m','y_n_m','z_n_m','h_m','V_TAS_mps','Mach','alpha_rad', ...
    'beta_rad','alpha_deg','beta_deg','gamma_n_deg','chi_n_deg', ...
    'WindB_vec','Accb_mps2','PosGPS_vec','gravity_vec','DCM_n2b','q'};
stateWidths = [ones(1,36),3,3,3,3,9,4];
[values,names] = appendBus(dataset,1,'state',stateNames,stateWidths,time,values,names);
[values,names] = appendBus(dataset,2,'atmosphere', ...
    {'Temperature_K','SoundSpeed_mps','AirPressure_Pa','AirDensity_kgpm3'}, ...
    ones(1,4),time,values,names);
[values,names] = appendBus(dataset,3,'force_moment',{'F_b_N','M_b_Nm'}, ...
    [3 3],time,values,names);
[values,names] = appendBus(dataset,4,'rpm',{'RPM1','RPM2','RPM3','RPM4'}, ...
    ones(1,4),time,values,names);
assert(size(values,2)==76,'输出应为 time + 75 个 double。');
tableOut = array2table(values,'VariableNames',names);
end

function [values,names] = appendBus(dataset,elementIndex,busName,fieldNames,widths,time,values,names)
element = dataset{elementIndex};
if isa(element,'Simulink.SimulationData.Signal')
    bus = element.Values;
else
    bus = element;
end
for fieldIndex=1:numel(fieldNames)
    fieldName=fieldNames{fieldIndex};
    data=timeseriesMatrix(bus.(fieldName),time,widths(fieldIndex));
    for k=1:widths(fieldIndex)
        values(:,end+1)=data(:,k); %#ok<AGROW>
        if widths(fieldIndex)==1
            names{end+1}=[busName '.' fieldName]; %#ok<AGROW>
        else
            names{end+1}=sprintf('%s.%s[%d]',busName,fieldName,k); %#ok<AGROW>
        end
    end
end
end

function data = timeseriesMatrix(ts,time,width)
if ~isequal(ts.Time(:),time)
    ts=resample(ts,time);
end
raw=ts.Data;
if size(raw,1)==numel(time)
    data=reshape(raw,numel(time),[]);
elseif size(raw,ndims(raw))==numel(time)
    order=[ndims(raw),1:ndims(raw)-1];
    data=reshape(permute(raw,order),numel(time),[]);
else
    error('无法识别 timeseries 数据布局。');
end
assert(size(data,2)==width,'输出字段宽度不匹配。');
end
