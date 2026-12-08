clc;
clear all;
%% 0. 将EOM设置成非Trim模式
TRIM_MODE = 0;

%% 暂时用一下
ModelParam_3DType = int16(3);

ModelInit_PosE=[0,0,0]; % 飞机初始位置，单位米
ModelInit_AngEuler=[0,0,0];% 飞机初始姿态，单位弧度
ModelParam_GPSLatLong = [40.1540302 116.2593683]; % 飞机初始的纬度和精度，单位度。
ModelParam_envAltitude = -50;     %原点的海拔高度，竖直向下为正，高于海平面填负值，单位米。
ModelInit_VelB=[0;0;0];  % 速度向量，地球坐标系的xyz速度（z向下为正）(m/s)
ModelInit_RateB=[0;0;0];  % 体坐标系下飞机角速度 (rad/s)

% % 电机模型参数
Motor.Cr = 12500; % 转速控制范围
Motor.Wb = 500; % 基础转速
Motor.T= 0.02; % 时间常数
Motor.Tmax = 600; % N


%% 初始化
Init_Geom;
Init_IC;

%% 数据读取
read_aeromain;
read_propmain;
load('Motordata_AllParams.mat', 'Motordata');

disp('----------initialization complete---------------')