%% =========================================================================
% 飞行器配平与多工况批量分析主脚本 (Trim_main.m)
% =========================================================================
clc; 
%% 0. 模型参数初始化
Init_CJ;
TRIM_MODE= 1;

%% 1. 【配置与初始化】
% --- 自动路径与环境管理 ---
trim_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(trim_dir, 'TrimFcn'));  
addpath(fullfile(trim_dir, '..'));       

% --- 基础设定 ---
config.excel_file   = 'TrimDef.xlsx';          
config.sheet_name   = 'steady_glide'; % 也可以是moment_equilibrium/ descending_turn/ steady_glide    
config.sim_model    = 'Model_CJ';    
  
% --- 设置边界 ---
config.bounds.phi_max_deg = 60;
config.bounds.theta_max_deg = 90;


%% 2. 【核心任务一：批量配平计算】
% 调用封装好的配平函数，返回所有工况的计算结果
results = run_trim(config);


%% 3. 【核心任务二：批量计算 A、B、C、D 矩阵 (Linearization)】
results = run_linearization(results, config);

%% 4. 【核心任务三：AB阵多工况出图】
% trimplot(results, config);

%% 0. 【验证任务：仿真验证与结果出图】（只适用于一个工况）
trim_verification(config, results, 7) % 1代表第一个工况
