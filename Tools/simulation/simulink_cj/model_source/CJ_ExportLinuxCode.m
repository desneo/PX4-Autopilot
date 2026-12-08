function buildInfo = CJ_ExportLinuxCode(outputRoot)
%CJ_EXPORTLINUXCODE 生成 CJ_Gazebo_Plant 的 Linux ERT C99 源代码。
%   buildInfo = CJ_ExportLinuxCode()
%   buildInfo = CJ_ExportLinuxCode(outputRoot)
%
% 该函数只生成代码，不调用 Windows 编译器。模型固定采用 ode4、1 ms、
% output/update 分离接口。若当前 MATLAB 已加载同名但来自其他工程的模型，
% 或目标模型/库存在未保存修改，函数会拒绝继续，避免误用旧内存模型。

projectRoot = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(outputRoot)
    outputRoot = fullfile(projectRoot, 'generated', 'linux_ert');
end
outputRoot = char(java.io.File(outputRoot).getCanonicalPath());
if ~isfolder(outputRoot)
    mkdir(outputRoot);
end

libraryFile = fullfile(projectRoot, 'library', 'library.slx');
modelFile = fullfile(projectRoot, 'CJ_Gazebo_Plant.slx');
assertModelSafe('library', libraryFile);
assertModelSafe('CJ_Gazebo_Plant', modelFile);

addpath(projectRoot, fullfile(projectRoot, 'library'));
initFile = strrep(fullfile(projectRoot, 'Init_CJ.m'), '''', '''''');
evalin('base', sprintf('run(''%s'');', initFile));
CJ_DefineBusTypes(projectRoot);

oldCacheFolder = Simulink.fileGenControl('get', 'CacheFolder');
oldCodeGenFolder = Simulink.fileGenControl('get', 'CodeGenFolder');
restoreFileGen = onCleanup(@() restoreFileGeneration( ...
    oldCacheFolder, oldCodeGenFolder)); %#ok<NASGU>
cacheRoot = fullfile(outputRoot, 'cache');
codeRoot = fullfile(outputRoot, 'code');
if ~isfolder(cacheRoot), mkdir(cacheRoot); end
if ~isfolder(codeRoot), mkdir(codeRoot); end
Simulink.fileGenControl('set', 'CacheFolder', cacheRoot, ...
    'CodeGenFolder', codeRoot, 'createDir', true);

libraryWasLoaded = bdIsLoaded('library');
modelWasLoaded = bdIsLoaded('CJ_Gazebo_Plant');
load_system(libraryFile);
load_system(modelFile);
mdl = 'CJ_Gazebo_Plant';

set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', '0.001', ...
    'SystemTargetFile', 'ert.tlc', ...
    'TargetLang', 'C', ...
    'TargetLangStandard', 'C99 (ISO)', ...
    'ProdHWDeviceType', 'Intel->x86-64 (Linux 64)', ...
    'CodeInterfacePackaging', 'Nonreusable function', ...
    'CombineOutputUpdateFcns', 'off', ...
    'GenCodeOnly', 'on');
set_param(mdl, 'SimulationCommand', 'update');

core = [mdl '/CJ_PlantCore'];
assert(strcmp(get_param(core, 'ReferenceBlock'), 'library/CJ_PlantCore'), ...
    'CJ_Gazebo_Plant/CJ_PlantCore 不是 canonical library link。');
assert(strcmp(get_param(core, 'LinkStatus'), 'resolved'), ...
    'CJ_Gazebo_Plant/CJ_PlantCore library link 未解析。');

buildInfo = slbuild(mdl, 'StandaloneRTWTarget');
copySolverRuntimeHeaders(codeRoot, mdl);

if ~modelWasLoaded, close_system(mdl, 0); end
if ~libraryWasLoaded && bdIsLoaded('library'), close_system('library', 0); end
fprintf('Linux ERT C99 code generated under: %s\n', codeRoot);
end

function copySolverRuntimeHeaders(codeRoot, modelName)
% ERT 的连续求解器头属于 MATLAB runtime include，不一定由 slbuild
% 自动复制到模型目录。为使交付源代码可脱离 MATLAB include 路径编译，
% 将本机同版本的两个原版头文件随生成物一起交付。
generatedModelRoot = fullfile(codeRoot, [modelName '_ert_rtw']);
runtimeRoot = fullfile(matlabroot, 'simulink', 'include');
headers = {'rtw_continuous.h','rtw_solver.h'};
for k = 1:numel(headers)
    source = fullfile(runtimeRoot, headers{k});
    destination = fullfile(generatedModelRoot, headers{k});
    assert(isfile(source), '缺少 MATLAB runtime header: %s', source);
    copyfile(source, destination, 'f');
end
end

function assertModelSafe(modelName, expectedFile)
if ~bdIsLoaded(modelName)
    return;
end
loadedFile = get_param(modelName, 'FileName');
expectedFile = char(java.io.File(expectedFile).getCanonicalPath());
loadedFile = char(java.io.File(loadedFile).getCanonicalPath());
if ~strcmpi(loadedFile, expectedFile)
    error('CJ:ConflictingLoadedModel', ...
        ['已加载同名模型 %s，但路径不是当前工程：\n%s\n' ...
         '请先手动处理并关闭该冲突模型；函数不会关闭或覆盖它。'], ...
        modelName, loadedFile);
end
if strcmp(get_param(modelName, 'Dirty'), 'on')
    error('CJ:DirtyLoadedModel', ...
        ['目标模型 %s 有未保存修改。请先保存或另存；' ...
         '函数不会丢弃未保存内容。'], modelName);
end
end

function restoreFileGeneration(previousCacheFolder, previousCodeGenFolder)
try
    Simulink.fileGenControl('set', ...
        'CacheFolder', previousCacheFolder, ...
        'CodeGenFolder', previousCodeGenFolder, ...
        'createDir', true);
catch restoreError
    warning('CJ:FileGenerationRestore', ...
        '无法恢复原 Simulink 文件生成目录：%s', restoreError.message);
end
end
