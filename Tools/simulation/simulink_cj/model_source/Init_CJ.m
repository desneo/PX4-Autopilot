% CJ工程初始化；保留调用方工作区，供模型和导出自动化共同使用。
cj_project_root = fileparts(mfilename('fullpath'));
addpath(cj_project_root, ...
    fullfile(cj_project_root, 'tool'), ...
    fullfile(cj_project_root, 'CJ data'), ...
    fullfile(cj_project_root, 'CJ data', 'data process'), ...
    fullfile(cj_project_root, 'library'));
%% 0. 将EOM设置成非Trim模式
TRIM_MODE = 0;

%% 暂时用一下
ModelParam_3DType = int16(3);

ModelInit_PosE=[0,0,0]; % 飞机初始位置，单位米
ModelInit_AngEuler=[0,0,0];% 飞机初始姿态，单位弧度
ModelParam_GPSLatLong = [40.1540302 116.2593683]; % 飞机初始的纬度和精度，单位度。
ModelParam_envAltitude = -50;     %原点的海拔高度，竖直向下为正，高于海平面填负值，单位米。
ModelInit_VelB=[0;0;0];  % 机体FRD速度向量(m/s)
ModelInit_RateB=[0;0;0];  % 体坐标系下飞机角速度 (rad/s)

% % 电机模型参数
Motor.Cr = 12500; % 转速控制范围
Motor.Wb = 500; % 基础转速
Motor.T= 0.02; % 时间常数
Motor.Tmax = 600; % N


%% 初始化
run(fullfile(cj_project_root, 'Init_Geom.m'));
run(fullfile(cj_project_root, 'Init_IC.m'));

%% 数据读取
% 数据脚本按相对工作簿名称读取；进入其数据目录后读取，再恢复调用方目录。
cj_previous_directory = pwd;
cj_directory_cleanup = onCleanup(@() cd(cj_previous_directory));
cd(fullfile(cj_project_root, 'CJ data'));
read_aeromain;
cd(fullfile(cj_project_root, 'CJ data', 'data source', '旋翼'));
read_propmain;
cd(cj_previous_directory);
load(fullfile(cj_project_root, 'Motordata_AllParams_KV380_1313.mat'), 'Motordata');

% 控制调试包装和Gazebo平台入口共用的稳定总线类型。
CJ_DefineBusTypes(cj_project_root);

disp('----------CJ初始化完成---------------')
