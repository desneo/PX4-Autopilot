function handoffZip = g2_cj_export_reference()
%G2_CJ_EXPORT_REFERENCE 为当前带 wind_ned 输入的同名模型导出两组基准。
% 用户先初始化 CJ，并由 g2_cj_enable_wind 原位接入第六根输入。
% 本函数不调用 Init_CJ、不清空工作区、不改原 CJ 或电机物理参数。
% 不创建模型备份或单独零风模型；零风只是当前模型的一组回归输入。
% 只生成一次代码，再依次运行零风／有风两组 Normal 仿真。
% 两个输入 CSV 与本文件同目录，包含 0:0.001:2 的全部 2001 行。

mdl = 'G2_CJ_Plant_Export';
scriptDir = fileparts(mfilename('fullpath'));
caseNames = {'zero', 'wind'};
inputNames = {'g2_reference_input.csv', 'g2_wind_input.csv'};
inputFiles = cellfun(@(n) fullfile(scriptDir, n), inputNames, 'UniformOutput', false);
dt = 0.001;
expectedTime = (0:2000)' * dt;
timeTolerance = 1e-10; % 仅允许时间的浮点舍入；不移动或裁剪采样点。

assert(bdIsLoaded(mdl), 'CJ:G2:ModelNotLoaded', ...
    '请先完成初始化并加载已接风的 %s；本函数不会调用 Init_CJ。', mdl);
assert(strcmp(get_param(mdl, 'SimulationStatus'), 'stopped'), ...
    'CJ:G2:ModelRunning', '请先停止导出模型的仿真。');
modelFile = get_param(mdl, 'FileName');
[~, loadedName, loadedExtension] = fileparts(modelFile);
assert(strcmp(loadedName, mdl) && strcmpi(loadedExtension, '.slx'), ...
    'CJ:G2:UnexpectedModel', '当前加载的模型必须是 %s.slx。', mdl);
physicsBefore = physicsConfiguration(mdl);
assert(strcmp(physicsBefore.Solver, 'ode4') && ...
    strcmp(physicsBefore.SolverType, 'Fixed-step') && ...
    abs(str2double(physicsBefore.FixedStep) - dt) <= eps(dt) * 8, ...
    'CJ:G2:UnexpectedSolver', ...
    '要求模型已配置 ode4、Fixed-step、0.001 s；本函数不会修改求解器。');
assert(strcmp(get_param(mdl, 'FastRestart'), 'off'), ...
    'CJ:G2:FastRestart', '请先关闭 Fast Restart，再生成及运行基准。');
assert(strcmp(physicsBefore.SystemTargetFile, 'ert.tlc') && ...
    strcmp(physicsBefore.TargetLang, 'C') && ...
    strcmp(physicsBefore.ProdHWDeviceType, 'Intel->x86-64 (Linux 64)') && ...
    strcmp(physicsBefore.GenCodeOnly, 'on'), ...
    'CJ:G2:UnexpectedCodeGeneration', ...
    '需要保持已确认的 ERT/C/Linux64/GenCodeOnly=on 配置。');
checkInitializationCallbacks(mdl);

rootInputNames = {'motor1', 'motor2', 'motor3', 'motor4', 'terrain', 'wind_ned'};
rootOutputNames = {'state', 'atmosphere', 'force_moment', 'rpm'};
inputBlocks = orderedRootPorts(mdl, 'Inport', rootInputNames);
orderedRootPorts(mdl, 'Outport', rootOutputNames);
checkInputDimensions(inputBlocks, [1, 1, 1, 1, 15, 3]);
assert(abs(str2double(get_param(inputBlocks{6}, 'SampleTime')) - dt) < 1e-12 && ...
    strcmp(get_param(inputBlocks{6}, 'Interpolate'), 'off'), ...
    'CJ:G2:WindSampleTime', '风输入须按 1 ms 主步采样并在积分步内保持。');
busFile = locateBusFile(fileparts(modelFile), scriptDir);
patchNames = {'g2_cj_enable_wind.m', 'g2_cj_route_wind_airdata.m'};
for k = 1:numel(patchNames)
    assert(isfile(fullfile(scriptDir, patchNames{k})), 'CJ:G2:PatchMissing', ...
        '同目录缺少本次接风脚本 %s；请放齐工具后再生成代码。', patchNames{k});
end

% 所有 CSV、输入维度和求解器检查都先于代码生成；无效输入不触发重编。
expectedColumns = [{'time'}, arrayfun(@(k) sprintf('motor%d', k), 1:4, ...
    'UniformOutput', false), arrayfun(@(k) sprintf('terrain%d', k), 1:15, ...
    'UniformOutput', false), {'wind_n', 'wind_e', 'wind_d'}];
caseData = cell(1, 2);
caseInputs = cell(1, 2);
for c = 1:2
    caseData{c} = readInputCase(inputFiles{c}, expectedColumns, ...
        expectedTime, timeTolerance);
    caseInputs{c} = makeInputDataset(caseData{c}, rootInputNames);
end
assert(all(all(caseData{1}(:, 21:23) == 0)), 'CJ:G2:ZeroWindCase', ...
    'g2_reference_input.csv 的 wind_n/e/d 必须全为零。');
assert(any(any(caseData{2}(:, 21:23) ~= 0)), 'CJ:G2:WindCaseMissing', ...
    'g2_wind_input.csv 必须包含至少一个非零风输入。');
assert(isequal(caseData{1}(:, 1:20), caseData{2}(:, 1:20)), ...
    'CJ:G2:CaseInputsDiffer', ...
    '零风／有风两组的时间、电机和地形输入必须相同，才能独立检查风作用。');

% 仅保存当前同名导出模型；不另存其他模型、不建立零风备份。
set_param(mdl, 'CombineOutputUpdateFcns', 'off');
save_system(mdl);
fprintf('正在唯一一次生成 %s：保留 CJ 电机、ode4 和 1 ms 步长。\n', mdl);
slbuild(mdl);
assert(strcmp(get_param(mdl, 'CombineOutputUpdateFcns'), 'off'), ...
    'CJ:G2:OutputUpdateSetting', '生成后 CombineOutputUpdateFcns 不是 off。');
assert(isequal(physicsBefore, physicsConfiguration(mdl)), ...
    'CJ:G2:PhysicsChanged', '构建期间求解器／目标配置发生改变。');

buildInfo = RTW.getBuildDir(mdl);
buildDir = buildInfo.BuildDirectory;
typesHeader = fullfile(buildDir, [mdl '_types.h']);
modelHeader = fullfile(buildDir, [mdl '.h']);
assert(isfile(typesHeader) && isfile(modelHeader), 'CJ:G2:HeadersMissing', ...
    '新生成目录缺少模型头文件或类型头文件：%s', buildDir);
schema = readGeneratedSchema(typesHeader, modelHeader, mdl, rootOutputNames);
checkGeneratedWindInput(typesHeader, modelHeader, mdl);

resultDir = newResultDirectory(scriptDir);
stagingDir = fullfile(resultDir, 'handoff');
mkdir(stagingDir);
handoffZip = fullfile(resultDir, 'CJ_G2_Wind_Handoff.zip');
% 在任何 Normal／物理断言之前准备当前模型及唯一源码包。
% 即使数值关系失败，诊断 ZIP 也能包含实际被测源码，而不是只有 MAT。
copyfile(modelFile, fullfile(stagingDir, [mdl '.slx']));
copyfile([mfilename('fullpath') '.m'], fullfile(stagingDir, 'g2_cj_export_reference.m'));
copyfile(busFile, fullfile(stagingDir, 'CJ_Export_BusTypes.mat'));
copyfile(typesHeader, fullfile(stagingDir, [mdl '_types.h']));
copyfile(modelHeader, fullfile(stagingDir, [mdl '.h']));
for k = 1:numel(patchNames)
    copyfile(fullfile(scriptDir, patchNames{k}), fullfile(stagingDir, patchNames{k}));
end
for c = 1:2
    writeNumericCsv(fullfile(stagingDir, inputNames{c}), expectedColumns, caseData{c});
end
codeZip = fullfile(stagingDir, 'CJ_G2_Wind_Code.zip');
loadedBuildInfo = load(fullfile(buildDir, 'buildInfo.mat'), 'buildInfo');
assert(isfield(loadedBuildInfo, 'buildInfo'), 'CJ:G2:BuildInfoMissing', ...
    '新生成 buildInfo.mat 中缺少 buildInfo 对象。');
packNGo(loadedBuildInfo.buildInfo, ...
    'packType', 'flat', 'minimalHeaders', true, 'ignoreFileMissing', false, ...
    'ignoreParseError', false, 'fileName', codeZip);
assert(isfile(codeZip), 'CJ:G2:CodeZipMissing', 'packNGo 没有生成源码包：%s', codeZip);

completedRawCases = 0;
validationPhase = 'normal_simulation';
activeCase = '';
try
caseOutputs = cell(1, 2);
for c = 1:2
    activeCase = caseNames{c};
    fprintf('正在执行 %s Normal 基准：0..2 s，输入为 1 ms 格点。\n', caseNames{c});
    inputDataset = caseInputs{c};
    simOut = simulateCase(mdl, inputDataset, inputBlocks);
    caseOutputs{c} = simOut;
    % 先逐组保存完整原始输出；随后扁平化失败也保留两组实测信号。
    baselineMat = fullfile(stagingDir, [caseNames{c} '_reference_baseline.mat']);
    save(baselineMat, 'simOut', 'inputDataset', '-v7.3');
    completedRawCases = c;
    fprintf('原始 %s 结果已保存：%s\n', caseNames{c}, baselineMat);
    assert(isequal(physicsBefore, physicsConfiguration(mdl)), ...
        'CJ:G2:PhysicsChanged', '%s 仿真后求解器／目标配置发生改变。', caseNames{c});
end

% 两组都已落盘之后再严格整理；未知字段或日志结构均报错，不漏列。
validationPhase = 'flatten_and_wind_relations';
caseBaselineData = cell(1, 2);
caseWindChecks = cell(1, 2);
for c = 1:2
    activeCase = caseNames{c};
    simOut = caseOutputs{c};
    [columnNames, baselineData, outputDatasetLabels, sampleMetadata] = ...
        flattenCase(simOut, schema, rootOutputNames, expectedTime, timeTolerance);
    caseBaselineData{c} = baselineData;
    baselineCsv = fullfile(stagingDir, [caseNames{c} '_reference_baseline.csv']);
    writeNumericCsv(baselineCsv, columnNames, baselineData);
    modelInfo = struct('Model', mdl, 'ModelFile', modelFile, ...
        'MATLABVersion', version, 'Release', version('-release'), ...
        'BuildDirectory', buildDir, 'PhysicsConfiguration', physicsBefore, ...
        'CombineOutputUpdateFcns', 'off', 'InputInterpolation', 'zoh', ...
        'TimeTolerance', timeTolerance, 'ExpectedSamples', numel(expectedTime), ...
        'CaseName', caseNames{c}, 'WindFrame', 'NED', ...
        'Flattening', 'generated C field order; MATLAB column-major within each signal');
    modelInfo.RootInputNames = rootInputNames;
    modelInfo.OutputDatasetLabels = outputDatasetLabels;
    modelInfo.SampleMetadata = sampleMetadata;
    modelInfo.WindSampleTimeSeconds = dt;
    baselineMat = fullfile(stagingDir, [caseNames{c} '_reference_baseline.mat']);
    save(baselineMat, 'columnNames', 'baselineData', 'schema', ...
        'modelInfo', 'sampleMetadata', '-append');
    writeReferenceInfo(fullfile(stagingDir, [caseNames{c} '_reference_info.ini']), ...
        modelInfo, size(baselineData, 2));
    % 先保存合法的全部输出，再执行代数检查；失败仍保留可诊断的数据。
    windCheck = checkWindRelation(columnNames, baselineData, caseData{c});
    caseWindChecks{c} = windCheck;
    modelInfo.WindCheck = windCheck;
    save(baselineMat, 'modelInfo', '-append');
end

% 同一电机/地形输入下，有风必须实际进入气动力计算，而非仅出现在日志里。
validationPhase = 'zero_vs_wind_force';
activeCase = 'zero_vs_wind';
forceColumns = signalColumns(columnNames, ...
    {'force_moment.F_b_N[1]', 'force_moment.F_b_N[2]', 'force_moment.F_b_N[3]'});
forceDifference = abs(caseBaselineData{2}(:, forceColumns) - ...
    caseBaselineData{1}(:, forceColumns));
maxForceDifference = max(forceDifference(:));
writeWindInterfaceCheck(fullfile(stagingDir, 'wind_interface_check.ini'), ...
    maxForceDifference, caseNames, caseWindChecks);
assert(maxForceDifference > 1e-8, 'CJ:G2:WindNotInDynamics', ...
    '有风与零风的合力没有明确差异，请检查风是否真正进入气动链路。');
writeValidationStatus(fullfile(stagingDir, 'validation_status.ini'), ...
    'passed', 'completed', '', completedRawCases, []);
archiveStaging(handoffZip, stagingDir);
catch validationError
    % 不重编、不重跑；保存已完成的实测数据和当前源码后仍传播原失败。
    try
        writeValidationStatus(fullfile(stagingDir, 'validation_status.ini'), ...
            'failed', validationPhase, activeCase, completedRawCases, validationError);
        archiveStaging(handoffZip, stagingDir);
        fprintf(2, '\n验证未通过；完整诊断包已保存：%s\n', handoffZip);
    catch packagingError
        fprintf(2, '\n验证失败且诊断 ZIP 生成失败：%s\n已有文件保留在：%s\n', ...
            packagingError.message, stagingDir);
    end
    rethrow(validationError);
end
fprintf('\n零风基准：%s\n', fullfile(stagingDir, 'zero_reference_baseline.csv'));
fprintf('有风基准：%s\n交付包：%s\n', ...
    fullfile(stagingDir, 'wind_reference_baseline.csv'), handoffZip);
fprintf('两组基准使用同一带风输入模型和同一新生成源码；请完整回传交付包。\n');
end

function indices = signalColumns(columns, required)
indices = zeros(1, numel(required));
for k = 1:numel(required)
    matches = find(strcmp(columns, required{k}));
    assert(numel(matches) == 1, 'CJ:G2:MissingCheckSignal', ...
        '风接口检查缺少唯一输出字段 %s。', required{k});
    indices(k) = matches;
end
end

function result = checkWindRelation(columns, data, input)
velocity = data(:, signalColumns(columns, ...
    {'state.u_b_mps', 'state.v_b_mps', 'state.w_b_mps'}));
airVelocity = data(:, signalColumns(columns, ...
    {'state.WindB_vec[1]', 'state.WindB_vec[2]', 'state.WindB_vec[3]'}));
tas = data(:, signalColumns(columns, {'state.V_TAS_mps'}));
dcmNames = arrayfun(@(k) sprintf('state.DCM_n2b[%d]', k), 1:9, ...
    'UniformOutput', false);
dcm = data(:, signalColumns(columns, dcmNames));
errors = zeros(size(data, 1), 1);
tasErrors = zeros(size(data, 1), 1);
tasAbsoluteTolerance = 1e-9;
tasRelativeTolerance = 1e-9;
for k = 1:size(data, 1)
    C = reshape(dcm(k, :), 3, 3);
    expected = velocity(k, :)' - C * input(k, 21:23)';
    errors(k) = max(abs(airVelocity(k, :)' - expected));
    assert(errors(k) <= 1e-9 * (1 + max(abs(expected))), ...
        'CJ:G2:WindRelation', 't=%.6f s 风入口/坐标关系不符，最大差值 %.12g m/s。', ...
        data(k, 1), errors(k));
    expectedTAS = norm(expected);
    tasErrors(k) = abs(tas(k) - expectedTAS);
    assert(tasErrors(k) <= tasAbsoluteTolerance + tasRelativeTolerance * expectedTAS, ...
        'CJ:G2:AirDataTAS', ...
        't=%.6f s TAS 未使用相对气流：V_TAS=%.12g，norm(Vb-C*wind)=%.12g，差值 %.12g m/s。', ...
        data(k, 1), tas(k), expectedTAS, tasErrors(k));
end
result = struct('MaxRelativeVelocityErrorMps', max(errors), ...
    'MaxTASErrorMps', max(tasErrors), ...
    'TASAbsoluteToleranceMps', tasAbsoluteTolerance, ...
    'TASRelativeTolerance', tasRelativeTolerance, ...
    'InitialWindNED', input(1, 21:23), ...
    'InitialRelativeAirVelocityBody', airVelocity(1, :));
end

function writeWindInterfaceCheck(path, maxForceDifference, caseNames, checks)
fid = fopen(path, 'w', 'n', 'UTF-8');
assert(fid ~= -1, 'CJ:G2:WindCheckFile', '无法保存风接口检查结果：%s', path);
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid, '# 只检查当前同名模型的风入口和数值接线，不评价气动标定精度。\n');
fprintf(fid, '[wind_interface]\nframe = NED\nunit = m/s\n');
fprintf(fid, 'max_zero_vs_wind_force_difference_N = %.17g\n', maxForceDifference);
fprintf(fid, 'force_difference_threshold_N = 1e-8\n');
fprintf(fid, 'relative_air_velocity_relation = Vb - DCM_n2b * wind_ned\n');
fprintf(fid, 'tas_relation = norm(Vb - DCM_n2b * wind_ned)\n');
for c = 1:numel(caseNames)
    result = checks{c};
    fprintf(fid, '\n[%s]\n', caseNames{c});
    fprintf(fid, 'max_relative_velocity_error_mps = %.17g\n', result.MaxRelativeVelocityErrorMps);
    fprintf(fid, 'max_tas_error_mps = %.17g\n', result.MaxTASErrorMps);
    fprintf(fid, 'tas_absolute_tolerance_mps = %.17g\n', result.TASAbsoluteToleranceMps);
    fprintf(fid, 'tas_relative_tolerance = %.17g\n', result.TASRelativeTolerance);
end
[message, errorNumber] = ferror(fid);
assert(errorNumber == 0, 'CJ:G2:WindCheckWrite', '写风接口检查结果失败：%s', message);
end

function writeValidationStatus(path, status, phase, activeCase, completedCases, exception)
fid = fopen(path, 'w', 'n', 'UTF-8');
assert(fid ~= -1, 'CJ:G2:ValidationStatusFile', '无法保存验证状态：%s', path);
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid, '# failed 诊断包不代表验证通过；不得当作合格模型发布。\n');
fprintf(fid, '[validation]\nstatus = %s\nphase = %s\ncase = %s\n', ...
    status, phase, activeCase);
fprintf(fid, 'raw_cases_completed = %d\nexpected_cases = 2\n', completedCases);
fprintf(fid, 'source_bundle_ready = true\n');
fprintf(fid, 'scope = wind_input_algebra_and_force_effect_not_calibration_accuracy\n');
if ~isempty(exception)
    message = regexprep(exception.message, '[\r\n]', ' ');
    fprintf(fid, 'error_identifier = %s\nerror_message = %s\n', ...
        exception.identifier, message);
end
[message, errorNumber] = ferror(fid);
assert(errorNumber == 0, 'CJ:G2:ValidationStatusWrite', '写验证状态失败：%s', message);
end

function archiveStaging(path, stagingDir)
files = dir(stagingDir);
files = files(~[files.isdir]);
zip(path, {files.name}, stagingDir);
assert(isfile(path), 'CJ:G2:HandoffZipMissing', '没有生成交付／诊断包：%s', path);
end

function checkInputDimensions(blocks, expectedWidths)
for k = 1:numel(blocks)
    text = get_param(blocks{k}, 'PortDimensions');
    dimensions = sscanf(regexprep(text, '[\[\],]', ' '), '%f');
    assert(~isempty(dimensions) && all(isfinite(dimensions)) && ...
        all(dimensions >= 1) && all(dimensions == fix(dimensions)) && ...
        prod(dimensions) == expectedWidths(k), 'CJ:G2:InputDimension', ...
        '输入 %s 的显式宽度必须为 %d，实际设置为 %s。', ...
        get_param(blocks{k}, 'Name'), expectedWidths(k), text);
end
end

function data = readInputCase(path, columns, time, tolerance)
assert(isfile(path), 'CJ:G2:InputMissing', '找不到输入 CSV：%s', path);
table = readtable(path, 'VariableNamingRule', 'preserve');
assert(isequal(table.Properties.VariableNames, columns), 'CJ:G2:InputColumns', ...
    '%s 的列必须依次为 time,motor1..4,terrain1..15,wind_n,wind_e,wind_d。', path);
data = table{:, :};
assert(isnumeric(data) && isreal(data) && all(isfinite(data(:))), ...
    'CJ:G2:InputData', '%s 必须全部是有限实数。', path);
checkTime(data(:, 1), time, tolerance, path);
assert(all(all(data(:, 2:5) >= 0 & data(:, 2:5) <= 1)), ...
    'CJ:G2:MotorRange', '%s 的四路电机输入必须处于 [0,1]。', path);
end

function dataset = makeInputDataset(data, names)
dataset = Simulink.SimulationData.Dataset;
for k = 1:numel(names)
    if k <= 4
        values = data(:, k + 1);
    elseif k == 5
        values = data(:, 6:20);
    else
        values = data(:, 21:23);
    end
    signal = timeseries(values, data(:, 1));
    signal.Name = names{k};
    signal.TimeInfo.Units = 'seconds';
    signal = setinterpmethod(signal, 'zoh');
    dataset = addElement(dataset, signal, names{k});
end
end

function simOut = simulateCase(mdl, inputDataset, blocks)
simIn = Simulink.SimulationInput(mdl);
simIn = setExternalInput(simIn, inputDataset);
simIn = setModelParameter(simIn, ...
    'SimulationMode', 'normal', 'StartTime', '0', 'StopTime', '2', ...
    'SaveOutput', 'on', 'OutputSaveName', 'g2_yout', ...
    'SaveTime', 'on', 'TimeSaveName', 'g2_tout', ...
    'SaveFormat', 'Dataset', 'DatasetSignalFormat', 'timeseries', ...
    'ReturnWorkspaceOutputs', 'on', 'LimitDataPoints', 'off', 'Decimation', '1');
for k = 1:numel(blocks)
    simIn = setBlockParameter(simIn, blocks{k}, 'Interpolate', 'off');
end
simOut = sim(simIn);
end

function [columns, data, labels, metadata] = flattenCase(simOut, schema, roots, time, tolerance)
checkTime(simOut.get('g2_tout'), time, tolerance, '仿真 tout');
yout = simOut.get('g2_yout');
assert(isa(yout, 'Simulink.SimulationData.Dataset') && numElements(yout) == numel(roots), ...
    'CJ:G2:OutputDataset', '根输出必须是四元素 Dataset：state/atmosphere/force_moment/rpm。');
columns = {'time'};
data = time;
labels = cell(1, numel(roots));
metadata = struct('Signal', {}, 'SourceSamples', {}, ...
    'SourceStepSeconds', {}, 'ExportStepSeconds', {}, 'Mapping', {});
for k = 1:numel(roots)
    element = getElement(yout, k);
    assert(isa(element, 'Simulink.SimulationData.Signal'), 'CJ:G2:OutputRootType', ...
        '第 %d 个根输出必须是 Signal。', k);
    % 根端口顺序已核实；标签可以继承上游信号或为空，保留标签供诊断。
    labels{k} = char(element.Name);
    [leafNames, leafData, leafMetadata] = flattenValue(element.Values, ...
        schema.Outputs(k).Type, schema.Outputs(k).Count, schema.Structs, ...
        roots{k}, time, tolerance);
    columns = [columns, leafNames]; %#ok<AGROW>
    data = [data, leafData]; %#ok<AGROW>
    metadata = [metadata, leafMetadata]; %#ok<AGROW>
end
assert(numel(unique(columns)) == numel(columns), 'CJ:G2:DuplicateColumn', ...
    '扁平输出存在重复列名。');
assert(size(data, 2) == 76, 'CJ:G2:OutputWidth', ...
    '应有 75 个输出加 time，实际宽度为 %d。', size(data, 2));
end

function checkGeneratedWindInput(typesHeader, modelHeader, mdl)
text = [fileread(typesHeader), newline, fileread(modelHeader)];
text = regexprep(text, '/\*[\s\S]*?\*/', '');
text = regexprep(text, '//[^\r\n]*', '');
parts = regexp(text, 'typedef\s+struct\s*\{([^{}]*)\}\s*(\w+)\s*;', 'tokens');
inputType = ['ExtU_' mdl '_T'];
body = '';
for k = 1:numel(parts)
    if strcmp(parts{k}{2}, inputType)
        body = parts{k}{1};
        break;
    end
end
assert(~isempty(body), 'CJ:G2:InputType', '新头文件缺少根输入类型 %s。', inputType);
fields = parseFields(body, inputType);
assert(numel(fields) == 6 && isequal([fields.Count], [1, 1, 1, 1, 15, 3]) && ...
    strcmp(fields(6).Name, 'wind_ned'), 'CJ:G2:GeneratedWindInput', ...
    '新生成输入接口必须保留前五路宽度并新增第六路 wind_ned[3]；请勿打包旧无风代码。');
end

function configuration = physicsConfiguration(mdl)
names = {'Solver', 'SolverType', 'FixedStep', 'SystemTargetFile', ...
    'TargetLang', 'ProdHWDeviceType', 'GenCodeOnly'};
configuration = struct;
for k = 1:numel(names)
    configuration.(names{k}) = get_param(mdl, names{k});
end
end

function checkInitializationCallbacks(mdl)
callbacks = {'InitFcn', 'StartFcn', 'StopFcn'};
for k = 1:numel(callbacks)
    code = get_param(mdl, callbacks{k});
    assert(isempty(regexpi(code, '\<Init_CJ\>|clear\s+all', 'once')), ...
        'CJ:G2:UnsafeCallback', ...
        '导出模型 %s 含 Init_CJ／clear all，请先检查，避免清空已初始化参数。', callbacks{k});
end
end

function blocks = orderedRootPorts(mdl, blockType, expectedNames)
blocks = find_system(mdl, 'SearchDepth', 1, 'BlockType', blockType);
assert(numel(blocks) == numel(expectedNames), 'CJ:G2:RootPorts', ...
    '根 %s 数量与本次输入／输出契约不一致。', blockType);
ports = cellfun(@(p) str2double(get_param(p, 'Port')), blocks);
[ports, order] = sort(ports);
blocks = blocks(order);
assert(isequal(ports(:)', 1:numel(expectedNames)), 'CJ:G2:PortOrder', ...
    '根 %s 的端口编号必须连续。', blockType);
for k = 1:numel(blocks)
    assert(strcmp(get_param(blocks{k}, 'Name'), expectedNames{k}), ...
        'CJ:G2:PortName', '第 %d 个 %s 应为 %s。', k, blockType, expectedNames{k});
end
end

function checkTime(actual, expected, tolerance, signalName)
assert(isnumeric(actual) && isreal(actual), 'CJ:G2:TimeType', ...
    '%s 的时间必须是实数。', signalName);
actual = double(actual(:));
assert(numel(actual) == numel(expected) && all(isfinite(actual)) && ...
    all(diff(actual) > 0) && all(abs(actual - expected) <= tolerance), ...
    'CJ:G2:TimeGrid', ...
    '%s 不严格对应 %d 点参考时间格；不裁剪或丢弃重复点。', ...
    signalName, numel(expected));
end

function schema = readGeneratedSchema(typesHeader, modelHeader, mdl, outputNames)
% 顺序直接取新生成头文件；不使用 fieldnames 的偶然顺序或手写字段清单。
text = [fileread(typesHeader), newline, fileread(modelHeader)];
text = regexprep(text, '/\*[\s\S]*?\*/', '');
text = regexprep(text, '//[^\r\n]*', '');
tokens = regexp(text, 'typedef\s+struct\s*\{([^{}]*)\}\s*(\w+)\s*;', 'tokens');
structs = containers.Map('KeyType', 'char', 'ValueType', 'any');
for k = 1:numel(tokens)
    structs(tokens{k}{2}) = tokens{k}{1};
end
outputType = ['ExtY_' mdl '_T'];
assert(isKey(structs, outputType), 'CJ:G2:OutputType', ...
    '新生成头文件缺少类型 %s。', outputType);
outputs = parseFields(structs(outputType), outputType);
assert(isequal({outputs.Name}, outputNames), 'CJ:G2:OutputTypeOrder', ...
    '新生成的根输出类型／顺序已改变，需要先核对接口。');
schema = struct('Outputs', outputs, 'Structs', structs, ...
    'TypesHeader', typesHeader, 'ModelHeader', modelHeader);
% 在仿真前确认数组宽度已正确解析，避免把合法的 2001x3 输出误判为标量。
widths = zeros(1, numel(outputs));
for k = 1:numel(outputs)
    widths(k) = countScalars(outputs(k).Type, outputs(k).Count, structs);
end
assert(isequal(widths, [61, 4, 6, 4]) && sum(widths) == 75, ...
    'CJ:G2:SchemaWidth', ...
    '生成类型的标量宽度应为 state=61、atmosphere=4、force_moment=6、rpm=4；实际为 [%s]，合计 %d。停止仿真，请检查类型解析或接口版本。', ...
    num2str(widths), sum(widths));
schema.OutputScalarCounts = widths;
end

function fields = parseFields(body, typeName)
parts = regexp(body, ';', 'split');
fields = struct('Type', {}, 'Name', {}, 'Count', {});
for k = 1:numel(parts)
    line = strtrim(parts{k});
    if isempty(line)
        continue;
    end
    % 数组与标量分别匹配，token 数量固定；不依赖可选嵌套 capture 的行为。
    token = regexp(line, ...
        '^(\w+)\s+(\w+)\s*\[\s*(\d+)\s*\]$', 'tokens', 'once');
    if ~isempty(token)
        assert(numel(token) == 3, 'CJ:G2:ArrayCapture', ...
            '%s 的数组声明必须得到类型、名称、长度三个字段：%s。', typeName, line);
        count = str2double(token{3});
    else
        token = regexp(line, '^(\w+)\s+(\w+)$', 'tokens', 'once');
        assert(numel(token) == 2, 'CJ:G2:UnsupportedCField', ...
            '无法无歧义解析 %s 的字段：%s。', typeName, line);
        count = 1;
    end
    assert(isfinite(count) && count >= 1 && count == fix(count), ...
        'CJ:G2:FieldCount', '%s 的数组长度无效。', typeName);
    fields(end + 1) = struct('Type', token{1}, 'Name', token{2}, 'Count', count); %#ok<AGROW>
end
end

function width = countScalars(cType, count, structs)
if isKey(structs, cType)
    fields = parseFields(structs(cType), cType);
    width = 0;
    for k = 1:numel(fields)
        width = width + countScalars(fields(k).Type, fields(k).Count, structs);
    end
    width = count * width;
else
    assert(ismember(cType, {'real_T', 'real32_T', 'double', 'float', ...
        'boolean_T', 'int8_T', 'uint8_T', 'int16_T', 'uint16_T', ...
        'int32_T', 'uint32_T', 'int64_T', 'uint64_T'}), ...
        'CJ:G2:UnsupportedCType', '生成接口含未知叶子类型 %s。', cType);
    width = count;
end
end

function [names, values, metadata] = flattenValue(value, cType, count, structs, path, time, tolerance)
while isa(value, 'Simulink.SimulationData.Signal')
    value = value.Values;
end
if isKey(structs, cType)
    assert(count == 1 && isstruct(value) && isscalar(value), ...
        'CJ:G2:BusRepresentation', ...
        '%s 应为结构体总线，叶子为 timeseries；实际为 %s。', path, class(value));
    fields = parseFields(structs(cType), cType);
    assert(isequal(sort(fieldnames(value)), sort({fields.Name}')), ...
        'CJ:G2:BusFields', '%s 的总线字段与生成代码不一致；不允许静默漏列。', path);
    names = {};
    values = zeros(numel(time), 0);
    metadata = struct('Signal', {}, 'SourceSamples', {}, ...
        'SourceStepSeconds', {}, 'ExportStepSeconds', {}, 'Mapping', {});
    for k = 1:numel(fields)
        f = fields(k);
        [childNames, childValues, childMetadata] = flattenValue(value.(f.Name), f.Type, ...
            f.Count, structs, [path '.' f.Name], time, tolerance);
        names = [names, childNames]; %#ok<AGROW>
        values = [values, childValues]; %#ok<AGROW>
        metadata = [metadata, childMetadata]; %#ok<AGROW>
    end
    return;
end
assert(ismember(cType, {'real_T', 'real32_T', 'double', 'float', ...
    'boolean_T', 'int8_T', 'uint8_T', 'int16_T', 'uint16_T', ...
    'int32_T', 'uint32_T', 'int64_T', 'uint64_T'}), ...
    'CJ:G2:UnsupportedCType', '%s 使用不支持的叶子类型 %s。', path, cType);
assert(isa(value, 'timeseries'), 'CJ:G2:LeafRepresentation', ...
    '%s 必须是 timeseries，实际为 %s；不执行无时间数据的推测转换。', path, class(value));
assert(any(strcmpi(value.TimeInfo.Units, {'seconds', 'second', 'sec', 's'})), ...
    'CJ:G2:TimeUnit', '%s 的时间单位不是秒。', path);
% RPM 根输出具有生成代码已核实的 100 Hz 采样／保持语义。
% 只对此四个精确命名叶子允许 201 点日志，并用整步索引零阶保持展开。
isRPM = count == 1 && any(strcmp(path, ...
    {'rpm.RPM1', 'rpm.RPM2', 'rpm.RPM3', 'rpm.RPM4'}));
rpmTime = (0:200)' * 0.01;
expandRPM = isRPM && numel(value.Time) == numel(rpmTime);
if expandRPM
    sourceTime = rpmTime;
    sourceStep = 0.01;
    mapping = 'generated_100Hz_zoh_to_1ms';
else
    sourceTime = time;
    sourceStep = 0.001;
    mapping = 'identity';
end
checkTime(value.Time, sourceTime, tolerance, path);
sampleCount = numel(sourceTime);
data = value.Data;
assert((isnumeric(data) || islogical(data)) && isreal(data) && ...
    numel(data) == sampleCount * count && all(isfinite(double(data(:)))), ...
    'CJ:G2:LeafData', '%s 的样本数量、宽度或数值与生成类型不一致。', path);
if value.IsTimeFirst
    assert(size(data, 1) == sampleCount, 'CJ:G2:TimeDimension', ...
        '%s 的首维与时间长度不一致。', path);
    values = reshape(double(data), sampleCount, count);
else
    assert(size(data, ndims(data)) == sampleCount, 'CJ:G2:TimeDimension', ...
        '%s 的末维与时间长度不一致。', path);
    % 每个采样点按 MATLAB 列优先展开，例如 3x3 DCM 的 9 个元素。
    values = reshape(double(data), count, sampleCount)';
end
if expandRPM
    % t=0.000..0.009 使用第 1 个样本，t=0.010 使用第 2 个样本；
    % t=2.000 使用最后一个样本，无线性插值、无外推、无最近邻匹配。
    sourceIndex = floor((0:(numel(time) - 1))' / 10) + 1;
    values = values(sourceIndex, :);
end
metadata = struct('Signal', path, 'SourceSamples', sampleCount, ...
    'SourceStepSeconds', sourceStep, 'ExportStepSeconds', 0.001, 'Mapping', mapping);
if count == 1
    names = {path};
else
    names = arrayfun(@(k) sprintf('%s[%d]', path, k), 1:count, 'UniformOutput', false);
end
end

function writeNumericCsv(path, names, values)
fid = fopen(path, 'w');
assert(fid ~= -1, 'CJ:G2:CsvOpen', '无法创建 CSV：%s', path);
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid, '%s\n', strjoin(names, ','));
format = [repmat('%.17g,', 1, size(values, 2) - 1), '%.17g\n'];
fprintf(fid, format, values');
[message, errorNumber] = ferror(fid);
assert(errorNumber == 0, 'CJ:G2:CsvWrite', '写 CSV 失败：%s；%s', path, message);
end

function path = locateBusFile(modelDir, scriptDir)
candidates = {fullfile(modelDir, 'CJ_Export_BusTypes.mat'), ...
    fullfile(scriptDir, 'CJ_Export_BusTypes.mat'), ...
    fullfile(scriptDir, '..', 'handoff', 'CJ_Export_BusTypes.mat')};
for k = 1:numel(candidates)
    if isfile(candidates{k})
        path = candidates{k};
        return;
    end
end
error('CJ:G2:BusFileMissing', ...
    '缺少 CJ_Export_BusTypes.mat；请放在导出模型目录或本脚本目录。');
end

function path = newResultDirectory(scriptDir)
base = fullfile(scriptDir, ['wind_reference_' datestr(now, 'yyyymmdd_HHMMSS')]);
path = base;
index = 1;
while isfolder(path) || isfile(path)
    path = sprintf('%s_%02d', base, index);
    index = index + 1;
end
[ok, message] = mkdir(path);
assert(ok, 'CJ:G2:ResultDirectory', '无法创建结果目录：%s', message);
end

function writeReferenceInfo(path, info, columns)
fid = fopen(path, 'w', 'n', 'UTF-8');
assert(fid ~= -1, 'CJ:G2:InfoOpen', '无法创建说明文件：%s', path);
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid, '# 同输入 Normal 基准与新生成代码；未修改电机物理模型。\n');
fprintf(fid, '[reference]\nmodel = %s\nrelease = %s\n', info.Model, info.Release);
fprintf(fid, 'case = %s\nwind_frame = %s\n', info.CaseName, info.WindFrame);
fprintf(fid, 'root_inputs = %s\n', strjoin(info.RootInputNames, ','));
fprintf(fid, 'code_generation_count = 1\nmodel_variants = 1\n');
fprintf(fid, 'solver = %s\nfixed_step_s = %s\n', ...
    info.PhysicsConfiguration.Solver, info.PhysicsConfiguration.FixedStep);
fprintf(fid, 'combine_output_update = off\nsimulation_mode = normal\n');
fprintf(fid, 'input_interpolation = zoh\nstart_time_s = 0\nstop_time_s = 2\n');
fprintf(fid, 'samples = %d\ncolumns_including_time = %d\n', info.ExpectedSamples, columns);
fprintf(fid, 'time_roundoff_tolerance_s = %.17g\n', info.TimeTolerance);
fprintf(fid, 'field_order = generated_types_header\narray_order = column_major\n');
fprintf(fid, 'rpm_source_grid_allowed_s = 0.001_or_0.01\n');
fprintf(fid, 'rpm_100hz_mapping = exact_zero_order_hold_every_10_export_steps\n');
rootNames = {'state', 'atmosphere', 'force_moment', 'rpm'};
for k = 1:numel(rootNames)
    label = regexprep(info.OutputDatasetLabels{k}, '[\r\n]', ' ');
    fprintf(fid, 'dataset_label_%s = %s\n', rootNames{k}, label);
end
fprintf(fid, '\n[sampling]\n');
for k = 1:numel(info.SampleMetadata)
    m = info.SampleMetadata(k);
    fprintf(fid, '# %s\n', m.Signal);
    fprintf(fid, '%s.source_samples = %d\n', m.Signal, m.SourceSamples);
    fprintf(fid, '%s.source_step_s = %.17g\n', m.Signal, m.SourceStepSeconds);
    fprintf(fid, '%s.mapping = %s\n', m.Signal, m.Mapping);
end
[message, errorNumber] = ferror(fid);
assert(errorNumber == 0, 'CJ:G2:InfoWrite', '写说明文件失败：%s；%s', path, message);
end
