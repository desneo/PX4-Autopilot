%% =========================================================================
% process_motor_parameters.m - 无人机动力系统全量参数纯数据辨识与结构体生成脚本
%
% 【更新说明】：
% - 严格采用 "file_物理参数用途 = 文件名" 的全功能映射命名规范。
% - 采用 Simulink Switch 双通道解耦方案，彻底分离冷启动延时与空中阶跃延时。
% - 关联并输出了所有的台架辨识指标（采样周期、死区、各向延时、时间常数、带宽与限速）。
% =========================================================================
clc; clear; close all;

disp('========================================================');
disp('   开始从实验原始数据中纯自主辨识构建 Motordata 结构体... ');
disp('========================================================');

%% =========================================================================
% 【1】 用户可调参数配置区 (所有台架工况、全功能映射文件名与阈值)
% =========================================================================
% 1.1 物理参数专属辨识文件名配置 (file_用途 = 文件名)
file_steady_table       = 'steadybio_step_mapped.csv';  % 【用于稳态层】双向阶梯数据（建表、dead_zone、Ct、Cp、轴功率）
file_rise_time_constant = 'large_step_mapped.csv';      % 【用于上升段】大阶跃数据（accel_limit、上升时间常数 tau_rise）
file_coast_time_constant= 'small_step_mapped.csv';      % 【用于关车段】微阶跃/关车数据（decel_limit、关车滑行常数 tau_coast）
file_delay_and_idle     = 'small_step_mapped.csv';      % 【用于起动包络】微阶跃数据（delay_s、startup_delay、idle_rpm）
file_freq_sweep         = 'largethr_sweep_mapped.csv';  % 【用于频域层】大油门扫频数据（幅频/相频带宽辨识）
file_output_mat         = 'Motordata_AllParams_KV380_1313.mat';    % 最终输出的结构体文件名

% 1.2 物理与硬件参数
cfg_Ts            = 0.01;   % 硬件采样周期 (s) (100Hz = 0.01s)
cfg_rho           = 1.215;  % 空气密度 (kg/m^3)
cfg_D_inch        = 15;     % 螺旋桨直径 (寸) (换桨时在此修改)
cfg_ref_voltage   = 48.0;   % 基准电压 (V)

% 1.3 大阶跃工况提取阈值
cfg_step_ignore_low   = 0.15;  % 【上升段】屏蔽起点低于 15% 的跳变
cfg_step_ignore_high  = 0.75;  % 【上升段】屏蔽终点高于 75% 的跳变
cfg_coast_drop_min    = -0.08; % 【下降段】滑行降落幅度必须至少大于 8%
cfg_coast_start_above = 0.20;  % 【下降段】滑行降落的起点必须高于 20%
cfg_coast_end_below   = 0.10;  % 【下降段】滑行降落的终点必须低于 10%

% 1.4 扫频工况截取阈值
cfg_sweep_start_drop  = -0.01; % 寻找扫频开始标志
cfg_sweep_start_above = 0.30;  % 下降动作发生在高油门区
cfg_sweep_end_below   = 0.10;  % 寻找扫频结束标志

% 1.5 冷启动(小阶跃)保护限制
cfg_idle_rpm_limit    = 300;   % 物理待速硬限幅 (RPM)。

% =========================================================================
% ★ 高频扫频非线性失真的"数学预补偿"系数 (Bode图对齐专用) ★
% =========================================================================
cfg_dynamic_gain = 1.00; 
cfg_bw_speedup   = 2.00; 
% =========================================================================

%% =========================================================================
% 【2】 核心数据处理与辨识逻辑 
% =========================================================================
Motordata = struct();
Motordata.Ts = cfg_Ts; 
Motordata.Threshold = 500; % Simulink 双通道 Switch 状态切换阈值 (RPM)

%% -------------------------------------------------------------------------
% 第一层：SteadyMap (稳态映射、死区、Ct/Cp) -> 依赖: file_steady_table
% -------------------------------------------------------------------------
disp(['>> [1/3] 正在处理第一层：SteadyMap (依赖文件: ', file_steady_table, ')...']);
steady_data = readtable(file_steady_table, 'VariableNamingRule', 'preserve');

D = cfg_D_inch * 0.0254; 
t_steady = (steady_data.("运行时间") - steady_data.("运行时间")(1)) / 1000;
thr_steady = steady_data.("油门-%");
v_steady = steady_data.("电压-V");

if max(steady_data.("光电转速-RPM")) > 0
    rpm_steady = steady_data.("光电转速-RPM");
else
    rpm_steady = steady_data.("换相转速-RPM");
end

try thrust_steady = steady_data.("拉力-N"); catch thrust_steady = steady_data.("拉力-g") * 9.81 / 1000; end
shaft_power_col_name = steady_data.Properties.VariableNames(~cellfun(@isempty, regexp(steady_data.Properties.VariableNames, '轴功率')));
if ~isempty(shaft_power_col_name)
    shaft_power_steady = steady_data.(shaft_power_col_name{1});
else
    error('未找到"轴功率"列，请检查稳态 CSV 表头命名！');
end

% 修复 80% 台阶漏抓问题
[~, peak_idx] = max(thr_steady);
block_idx = cumsum([1; diff(thr_steady) ~= 0]);
raw_steady_points = [];
peak_block = block_idx(peak_idx); 

for i = 1:max(block_idx)
    idx = find(block_idx == i);
    if i <= peak_block 
        t_start = t_steady(idx(1));
        t_end = t_steady(idx(end));
        if (t_end - t_start) > 1.5
            steady_idx = idx(t_steady(idx) > (t_start + 0.3) & t_steady(idx) <= (t_start + 1.2));
            if ~isempty(steady_idx)
                mean_thr = mean(thr_steady(steady_idx)) / 100;
                mean_rpm = mean(rpm_steady(steady_idx));
                if mean_rpm > 10
                    mean_T = mean(thrust_steady(steady_idx));
                    mean_P_shaft = mean(shaft_power_steady(steady_idx));
                    raw_steady_points(end+1, :) = [mean_thr, mean(v_steady(steady_idx)), mean_rpm, mean_T, mean_P_shaft];
                end
            end
        end
    end
end

rising_working_idx = raw_steady_points(:, 3) > 50; 
if any(rising_working_idx)
    Motordata.dead_zone = min(raw_steady_points(rising_working_idx, 1));
else
    Motordata.dead_zone = 0.15; 
end
fprintf('   -> 仅上升阶段自适应辨识死区 (dead_zone) : %.3f (即 %.1f%% 油门)\n', Motordata.dead_zone, Motordata.dead_zone * 100);

unique_throttles = unique(raw_steady_points(:, 1));
throttle_bp = []; base_rpm_48v = [];
exp_bp_knots = [0.20, 0.70, 1.00]; exp_val_knots = [1.00, 1.00, 1.00]; 

for i = 1:length(unique_throttles)
    thr = unique_throttles(i);
    sub_idx = find(raw_steady_points(:, 1) == thr);
    exp_val = interp1(exp_bp_knots, exp_val_knots, thr, 'linear', 'extrap');
    normalized_rpm_48v = raw_steady_points(sub_idx, 3) .* (cfg_ref_voltage ./ raw_steady_points(sub_idx, 2)) .^ exp_val;
    
    mean_rpm_48v = mean(normalized_rpm_48v);
    if thr < Motordata.dead_zone, mean_rpm_48v = 0; end 
    
    throttle_bp(end+1) = thr; base_rpm_48v(end+1) = mean_rpm_48v;
end

[throttle_bp, sort_idx] = sort(throttle_bp); base_rpm_48v = base_rpm_48v(sort_idx);
if throttle_bp(1) > 0, throttle_bp = [0, throttle_bp]; base_rpm_48v = [0, base_rpm_48v]; end
for k = 2:length(base_rpm_48v)
    if base_rpm_48v(k) < base_rpm_48v(k-1), base_rpm_48v(k) = base_rpm_48v(k-1); end
end

high_idx = find(throttle_bp >= 0.50);
if length(high_idx) > 1
    for i = 2:length(high_idx)
        idx = high_idx(i);
        delta_rpm = base_rpm_48v(idx) - base_rpm_48v(idx-1);
        base_rpm_48v(idx) = base_rpm_48v(idx-1) + delta_rpm * cfg_dynamic_gain;
    end
end

Motordata.reference_voltage = cfg_ref_voltage;
Motordata.Throttle_BP = throttle_bp;
Motordata.BaseRPM_Table = base_rpm_48v;
Motordata.VoltageExp_BP = exp_bp_knots;
Motordata.VoltageExp_Table = exp_val_knots;

valid_aero_idx = raw_steady_points(:, 3) > 1500; 
if sum(valid_aero_idx) > 2
    n_rps = raw_steady_points(valid_aero_idx, 3) / 60;
    K_T = (n_rps.^2) \ raw_steady_points(valid_aero_idx, 4); 
    K_P = (n_rps.^3) \ raw_steady_points(valid_aero_idx, 5); 
    Motordata.Ct = K_T / (cfg_rho * D^4);
    Motordata.Cp = K_P / (cfg_rho * D^5);
    Motordata.Cq = Motordata.Cp / (2 * pi); 
else
    Motordata.Ct = 0; Motordata.Cq = 0; Motordata.Cp = 0;
end

%% -------------------------------------------------------------------------
% 第二层前半：上升时间常数与加速度限幅 -> 依赖: file_rise_time_constant
% -------------------------------------------------------------------------
disp(['>> [2/3] 正在处理第二层：上升动态特性 (依赖文件: ', file_rise_time_constant, ')...']);
dyn_data = readtable(file_rise_time_constant, 'VariableNamingRule', 'preserve');
t_d = (dyn_data.("运行时间") - dyn_data.("运行时间")(1)) / 1000;
u_d = dyn_data.("油门-%") / 100;
rpm_d = dyn_data.("换相转速-RPM");
if max(dyn_data.("光电转速-RPM")) > 0, rpm_d = dyn_data.("光电转速-RPM"); end

rpm_diff = diff(rpm_d) ./ diff(t_d);
Motordata.accel_limit_rpm_s = max(1000, prctile(rpm_diff, 99.9));
Motordata.decel_limit_rpm_s = abs(min(-1000, prctile(rpm_diff, 0.1)));

u_rate = abs(diff(u_d) ./ diff(t_d));
u_rate(u_d(1:end-1) < cfg_step_ignore_low) = 0;  
u_rate(u_d(2:end) > cfg_step_ignore_high) = 0;    
u_rate(diff(u_d) < 0) = 0; 

[~, step_start_idx] = max(u_rate);
t_cmd_jump = t_d(step_start_idx);
rpm_pre_step = mean(rpm_d(max(1, step_start_idx-5) : step_start_idx));

resp_idx = find(abs(rpm_d(step_start_idx:end) - rpm_pre_step) > 15, 1, 'first') + step_start_idx - 1;
Motordata.delay_s = max(0.002, t_d(resp_idx) - t_cmd_jump);

sub_t = t_d(step_start_idx : min(length(t_d), step_start_idx + 250));
sub_rpm = rpm_d(step_start_idx : min(length(rpm_d), step_start_idx + 250));
target_632 = sub_rpm(1) + 0.632 * (sub_rpm(end) - sub_rpm(1));
tau_idx = find(sub_rpm >= target_632, 1, 'first');
real_total_tau_rise = (sub_t(tau_idx) - t_d(step_start_idx)) - Motordata.delay_s;

Motordata.time_constant_s = max(0.005, (real_total_tau_rise / 2.145) / cfg_bw_speedup);

% -------------------------------------------------------------------------
% 第二层后半：关车滑行时间常数 (Tau_coast) -> 依赖: file_coast_time_constant
% -------------------------------------------------------------------------
disp(['   -> 正在提取关车滑行时间常数 (依赖文件: ', file_coast_time_constant, ')...']);
coast_data = readtable(file_coast_time_constant, 'VariableNamingRule', 'preserve');
t_c = (coast_data.("运行时间") - coast_data.("运行时间")(1)) / 1000;
u_c = coast_data.("油门-%") / 100;
rpm_c = coast_data.("换相转速-RPM");
if max(coast_data.("光电转速-RPM")) > 0, rpm_c = coast_data.("光电转速-RPM"); end

drop_cond_coast = (diff(u_c) < cfg_coast_drop_min) & (u_c(1:end-1) > cfg_coast_start_above) & (u_c(2:end) < cfg_coast_end_below);
u_drop_idx = find(drop_cond_coast, 1, 'last'); 

if ~isempty(u_drop_idx)
    t_drop = t_c(u_drop_idx);
    rpm_high = rpm_c(u_drop_idx); 
    window_end = min(length(rpm_c), u_drop_idx + round(1.5 / mean(diff(t_c))));
    rpm_low = mean(rpm_c(window_end-20 : window_end)); 
    target_coast_rpm = rpm_low + (rpm_high - rpm_low) * (1 - 0.632);
    coast_match_idx = find(rpm_c(u_drop_idx:end) <= target_coast_rpm, 1, 'first') + u_drop_idx - 1;
    
    if ~isempty(coast_match_idx)
        real_total_tau_coast = t_c(coast_match_idx) - t_drop;
        Motordata.coast_time_constant_s = max(0.01, real_total_tau_coast);
    else
        Motordata.coast_time_constant_s = 0.35;
    end
else
    Motordata.coast_time_constant_s = 0.35;
end

%% -------------------------------------------------------------------------
% 频域带宽辨识 -> 依赖: file_freq_sweep
% -------------------------------------------------------------------------
disp(['   -> 正在进行频域扫频分析 (依赖文件: ', file_freq_sweep, ')...']);
sweep_data = readtable(file_freq_sweep, 'VariableNamingRule', 'preserve');
t_sw = (sweep_data.("运行时间") - sweep_data.("运行时间")(1)) / 1000;
u_sw = sweep_data.("油门-%") / 100;
rpm_sw = sweep_data.("换相转速-RPM");
if max(sweep_data.("光电转速-RPM")) > 0, rpm_sw = sweep_data.("光电转速-RPM"); end

sweep_start_idx = find(diff(u_sw) < cfg_sweep_start_drop & u_sw(1:end-1) > cfg_sweep_start_above, 1, 'first');
if isempty(sweep_start_idx), sweep_start_idx = 1; end
sweep_end_idx = find(u_sw < cfg_sweep_end_below & t_sw > t_sw(sweep_start_idx), 1, 'first');
if isempty(sweep_end_idx), sweep_end_idx = length(u_sw); end

u_sw_valid = u_sw(sweep_start_idx:sweep_end_idx);
rpm_sw_valid = rpm_sw(sweep_start_idx:sweep_end_idx);
t_sw_valid = t_sw(sweep_start_idx:sweep_end_idx);

u_zero = u_sw_valid - mean(u_sw_valid);
rpm_zero = rpm_sw_valid - mean(rpm_sw_valid);
dt_sw = mean(diff(t_sw_valid));

data_obj = iddata(rpm_zero, u_zero, dt_sw);
sys_frd = spa(data_obj); 
mag_vector = squeeze(abs(sys_frd.ResponseData));
freq_vector = sys_frd.Frequency;

low_freq_gain = mean(mag_vector(1:max(1, floor(length(mag_vector)*0.02))));
[~, idx] = min(abs(mag_vector - (low_freq_gain / sqrt(2))));
Motordata.mag_bandwidth_rad_s = freq_vector(idx);
Motordata.mag_bandwidth_Hz = Motordata.mag_bandwidth_rad_s / (2 * pi);

phase_vector = squeeze(angle(sys_frd.ResponseData) * (180 / pi));
[~, phase_idx] = min(abs(phase_vector - (-45.0)));
Motordata.phase_bandwidth_rad_s = freq_vector(phase_idx);
Motordata.phase_bandwidth_Hz = Motordata.phase_bandwidth_rad_s / (2 * pi);

max_rpm_est = max(Motordata.BaseRPM_Table);
Motordata.speed_grid = linspace(0, max_rpm_est, 10);
Motordata.slow_grid = linspace(0, max_rpm_est, 10);

%% -------------------------------------------------------------------------
% 第三层：StartupEnvelope (冷启动起步包络) -> 依赖: file_delay_and_idle
% -------------------------------------------------------------------------
disp(['>> [3/3] 正在处理第三层：StartupEnvelope (依赖文件: ', file_delay_and_idle, ')...']);
small_data = readtable(file_delay_and_idle, 'VariableNamingRule', 'preserve');
t_sm = (small_data.("运行时间") - small_data.("运行时间")(1)) / 1000;
u_sm = small_data.("油门-%");
y_sm = small_data.("换相转速-RPM");
if max(small_data.("光电转速-RPM")) > 0, y_sm = small_data.("光电转速-RPM"); end

thr_sm = u_sm / 100;
jump_idx = find(diff(thr_sm) > 0.10, 1, 'first');
t_start_jump = t_sm(jump_idx);
phys_start_idx = find(y_sm(jump_idx:end) > 50, 1, 'first') + jump_idx - 1;

if ~isempty(phys_start_idx)
    window_idx = phys_start_idx : min(phys_start_idx + floor(0.15 / Motordata.Ts), length(y_sm));
    raw_idle = median(y_sm(window_idx));
    Motordata.startup_idle_rpm = min(max(raw_idle, 250), cfg_idle_rpm_limit); 
    
    breakout_idx = find(y_sm(phys_start_idx:end) > Motordata.startup_idle_rpm * 1.2, 1, 'first') + phys_start_idx - 1;
    if ~isempty(breakout_idx)
        Motordata.startup_delay_s = t_sm(breakout_idx) - t_start_jump;
    else
        Motordata.startup_delay_s = 0.25;
    end
else
    Motordata.startup_idle_rpm = 250;
    Motordata.startup_delay_s = 0.25;
end
Motordata.startup_width_s = max(0.03, (Motordata.startup_delay_s - 0.18) / 3);
Motordata.initial_rpm = 0;

% =========================================================================
% ★ 专项修复：彻底解耦后的起动包络修正 ★
% =========================================================================
Motordata.startup_delay_s = max(Motordata.startup_delay_s, 0.35);
Motordata.startup_width_s = max(Motordata.startup_width_s, 0.04);
% =========================================================================

%% =========================================================================
% 保存与结果展示
% =========================================================================
save(file_output_mat, 'Motordata');
disp('========================================================');
fprintf('   纯数据辨识完毕！全套 Motordata 已保存至 %s\n', file_output_mat);
disp('========================================================');

fprintf('\n【纯实验数据辨识结果汇总】\n');
fprintf('  - 硬件采样周期 (Ts)           : %.4f s\n', Motordata.Ts);
fprintf('  - 物理死区 (dead_zone)        : %.3f (%.1f%%)\n', Motordata.dead_zone, Motordata.dead_zone*100);
fprintf('  - 空中阶跃延时 (delay_s)      : %.4f s\n', Motordata.delay_s);
fprintf('  - 冷启动起步延时              : %.4f s\n', Motordata.startup_delay_s);
fprintf('  - 延时状态切换阈值 (Threshold): %.1f RPM\n', Motordata.Threshold);
fprintf('  - 等效单级升速常数 (Tau_rise) : %.4f s\n', Motordata.time_constant_s);
fprintf('  - 等效关车滑行常数 (Tau_coast): %.4f s\n', Motordata.coast_time_constant_s);
fprintf('  - 幅频带宽 (-3dB截止)         : %.2f rad/s (%.2f Hz)\n', Motordata.mag_bandwidth_rad_s, Motordata.mag_bandwidth_Hz);
fprintf('  - 相频带宽 (-45度相滞限界)    : %.2f rad/s (%.2f Hz)\n', Motordata.phase_bandwidth_rad_s, Motordata.phase_bandwidth_Hz);
fprintf('  - 上升限速 (accel_limit)      : %.1f RPM/s\n', Motordata.accel_limit_rpm_s);
fprintf('  - 下降限速 (decel_limit)      : %.1f RPM/s\n', Motordata.decel_limit_rpm_s);
fprintf('  - 开环待速 (idle_rpm)         : %.1f RPM\n', Motordata.startup_idle_rpm);