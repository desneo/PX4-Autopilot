%% =========================================================================
%  motormdl_verify.m - 三层非线性电机模型时域与频域综合验证脚本
%  
%  【台架测试数据与验证目标对照指南】：
%   1. 'largethr_sweep.csv' (全频段扫频 / 悬停点扫频 / 大油门扫频)
%      - 验证内容：全频段频域响应（Bode图）、加减速物理限速（accel/decel limits）、系统全局动态惯性
%   2. 'PRBS_step.csv' (PRBS 伪随机序列测试)
%      - 验证内容：多变频激励下的综合时域跟随能力、非线性切换平滑度、全频段鲁棒性
%   3. 'small_step.csv' (微阶跃冷启动测试，如 0% -> 24%)
%      - 验证内容：第三层起动包络（StartupEnvelope）、开环待速平台（250 RPM）、闭环切入延迟与死区
%   4. 'large_step.csv' (大阶跃满油门测试，如 24% -> 100% -> 0%)
%      - 验证内容：大负荷下的最大加减速饱和极限、电压跌落修正（VoltageExponent）
% =========================================================================
clc; clear; close all;

model_name = 'motormdl'; % 确保你的 Simulink 模型名字是这个

%% =========================================================================
%  1. 验证工况选择与数据加载
%  ========================================================================
% 请根据你想验证的内容，将下面的文件名切换为对应的测试 CSV 文件：
test_file = 'steadybio_step_mapped.csv'; 

disp('========================================================');
fprintf('>> [验证任务启动] 当前测试工况文件: %s\n', test_file);
disp('========================================================');

if ~exist(test_file, 'file')
    error('未找到指定的测试文件: %s，请检查当前目录下是否有该文件！', test_file);
end

data = readtable(test_file, 'VariableNamingRule', 'preserve');
t_ms = data.("运行时间");
t = (t_ms - t_ms(1)) / 1000; % 转换为从 0 开始的秒数

%% =========================================================================
%  2. 提取输入激励信号与真实反馈
% =========================================================================
throttle_cmd = data.("油门-%") / 100;    % 归一化油门 (0 ~ 1)
vbus_data    = data.("电压-V");          % 实时电池电压数据

if max(data.("光电转速-RPM")) > 0
    real_rpm = data.("光电转速-RPM"); 
else
    real_rpm = data.("换相转速-RPM"); 
end

% 创建 Simulink 专用的 timeseries 对象 (供 From Workspace 模块调用)
sim_Throttle = timeseries(throttle_cmd, t);
sim_Voltage  = timeseries(vbus_data, t);
disp('>> 输入信号 sim_Throttle 和实时电压前馈 sim_Voltage 已就绪。');

%% =========================================================================
%  3. 自动载入全套 3 层物理参数结构体
% =========================================================================
if exist('Motordata_AllParams.mat', 'file')
    load('Motordata_AllParams.mat', 'Motordata');
    disp('>> 成功加载 Motordata_AllParams.mat (包含稳态、动态、冷启动全套参数)！');
else
    error('未检测到 Motordata_AllParams.mat 文件，请先运行参数提取主脚本！');
end

%% =========================================================================
%  4. 自动运行 Simulink 仿真
% =========================================================================
disp('>> 正在启动 Simulink 非线性模型仿真...');
simStopTime = t(end);
out = sim(model_name, ...
    'StopTime', num2str(simStopTime), ...
    'SolverType', 'Variable-step', ...
    'MaxStep', '0.01'); 
disp('>> 仿真完成！正在生成时域与频域对比分析图...');

%% =========================================================================
%  5. 提取仿真结果并绘制时域对比图
% =========================================================================
% 注：请确保你在 Simulink 中把最终输出接到了名为 sim_rpm 的 To Workspace 模块
t_sim = out.sim_rpm.Time;
rpm_sim = out.sim_rpm.Data;

figure('Name', '三层非线性电机模型时域验证', 'Position', [100, 100, 1000, 500]);
plot(t, real_rpm, 'k', 'LineWidth', 1.5, 'DisplayName', '台架真实转速');
hold on;
plot(t_sim, rpm_sim, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Simulink 模型输出');
grid on;
xlabel('时间 (s)');
ylabel('转速 (RPM)');
legend('Location', 'best');
title(['电机模型时域响应对比验证 - 测试工况: ', test_file], 'Interpreter', 'none');

%% =========================================================================
%  6. 生成并绘制经验 Bode 图 (频域对比分析)
% =========================================================================
% 注：Bode 图对于扫频 (Sweep) 或 PRBS 动态数据意义最大，阶跃数据低频置信度较低
disp('>> 正在计算经验频域响应 (Bode图)...');
dt = mean(diff(t));
fs = 1 / dt;
rpm_sim_interp = interp1(t_sim, rpm_sim, t, 'linear', 'extrap');

window_len = floor(length(t) / 4);
window = hann(window_len); 
noverlap = floor(window_len / 2);
nfft = max(256, 2^nextpow2(window_len));

[Txy_real, f_out] = tfestimate(throttle_cmd, real_rpm, window, noverlap, nfft, fs);
mag_real = 20 * log10(abs(Txy_real));
phase_real = rad2deg(angle(Txy_real));

[Txy_sim, ~] = tfestimate(throttle_cmd, rpm_sim_interp, window, noverlap, nfft, fs);
mag_sim = 20 * log10(abs(Txy_sim));
phase_sim = rad2deg(angle(Txy_sim));

valid_idx = f_out >= 0.1 & f_out <= 10; % 关注 0.1Hz ~ 10Hz 有效频段

figure('Name', '三层非线性电机模型频域验证', 'Position', [150, 150, 800, 600]);

% --- 幅频特性 (Magnitude) ---
subplot(2,1,1);
semilogx(f_out(valid_idx), mag_real(valid_idx), 'k', 'LineWidth', 1.5, 'DisplayName', '台架真实系统');
hold on;
semilogx(f_out(valid_idx), mag_sim(valid_idx), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Simulink 模型');
grid on;
ylabel('幅值 Magnitude (dB)');
title(['系统经验 Bode 图对比 - 测试工况: ', test_file], 'Interpreter', 'none');
legend('Location', 'best');

% --- 相频特性 (Phase) ---
subplot(2,1,2);
semilogx(f_out(valid_idx), phase_real(valid_idx), 'k', 'LineWidth', 1.5, 'DisplayName', '台架真实系统');
hold on;
semilogx(f_out(valid_idx), phase_sim(valid_idx), 'r--', 'LineWidth', 1.5, 'DisplayName', 'Simulink 模型');
grid on;
xlabel('频率 Frequency (Hz)');
ylabel('相位 Phase (deg)');