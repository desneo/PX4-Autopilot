% 台架数据映射：PWM -> DShot 油门百分比
% 适用场景: 尾座式无人机动力系统台架辨识，统一台架油门与飞控指令
% 依赖文件: 含有 'PWM'、'换相转速'、'油门' 列的台架CSV数据，需包含 steadybio_step.csv

clc; clear; close all;

%% ==================== 用户配置区 ====================
% 1. 文件夹配置 (输入存放台架CSV的文件夹名，如果是当前目录可填 '.')
folder_name = 'V5315KV300_1512_tx4h1'; 

% 2. 台架PWM范围 (台架设定的输出PWM指令范围，用于参考和兜底检查)
bench_pwm_min = 1090; 
bench_pwm_max = 1900; 

% 3. DShot 转速标定点
% 点 1
dshot_idle_1 = 0.0987;
rpm_idle_1   = 3036;

% 点 2
dshot_idle_2 = 0.2342; 
rpm_idle_2   = 5205;

%% ==================== 创建输出目录 ====================
% 获取原文件夹名称，创建 原文件夹名+_mapped 的新文件夹
if strcmp(folder_name, '.') || strcmp(folder_name, '.\') || strcmp(folder_name, './')
    [~, current_folder_name, ~] = fileparts(pwd);
    out_folder = [current_folder_name, '_mapped'];
else
    out_folder = [folder_name, '_mapped'];
end

if ~exist(out_folder, 'dir')
    mkdir(out_folder);
end

%% ==================== 处理逻辑区 ====================
% 1. 强制读取 steadybio_step.csv 作为建立 PWM-RPM 映射的基准
base_file = fullfile(folder_name, 'steadybio_step.csv');
if ~exist(base_file, 'file')
    error('未找到指定的映射参考文件: %s\n请确保当前路径下存在 steadybio_step.csv。', base_file);
end

disp('正在提取 steadybio_step.csv 的阶跃稳态数据，建立 RPM -> PWM 映射关系...');

% 保留原始列名，避免特殊符号被MATLAB强行转义报错
opts = detectImportOptions(base_file, 'VariableNamingRule', 'preserve');
base_data = readtable(base_file, opts);

% 提取列名并通过关键字匹配对应的列
col_names = base_data.Properties.VariableNames;
pwm_col_name = col_names{contains(col_names, 'PWM')};
rpm_col_name = col_names{contains(col_names, '换相转速')}; 
thr_col_name = col_names{contains(col_names, '油门')};

base_pwm = base_data.(pwm_col_name);
base_rpm = base_data.(rpm_col_name);

% 对阶跃数据中的每个PWM指令组取 RPM 的中位数。
unique_pwms = unique(base_pwm);
mean_rpms = zeros(size(unique_pwms));

for i = 1:length(unique_pwms)
    mean_rpms(i) = median(base_rpm(base_pwm == unique_pwms(i))); 
end

% 过滤掉电机未启动时的数据 (RPM 极小)，确保映射曲线单调递增
valid_idx = mean_rpms > 100;
interp_pwms = unique_pwms(valid_idx);
interp_rpms = mean_rpms(valid_idx);

if length(interp_pwms) < 2
    error('有效稳态转速数据不足，无法建立 PWM-RPM 插值表。');
end

% 确保 X 轴（RPM）严格单调，以使用 interp1
[interp_rpms_unique, unique_idx] = unique(interp_rpms);
interp_pwms_unique = interp_pwms(unique_idx);

% 2. 线性插值：输入目标RPM，求出台架所处的 PWM 节点
pwm_idle_1 = interp1(interp_rpms_unique, interp_pwms_unique, rpm_idle_1, 'linear', 'extrap');
pwm_idle_2 = interp1(interp_rpms_unique, interp_pwms_unique, rpm_idle_2, 'linear', 'extrap');

fprintf('\n【标定映射点验证】\n');
fprintf('  DShot %.1f%% (RPM=%d) 对应台架 PWM = %.2f\n', dshot_idle_1*100, rpm_idle_1, pwm_idle_1);
fprintf('  DShot %.1f%% (RPM=%d) 对应台架 PWM = %.2f\n', dshot_idle_2*100, rpm_idle_2, pwm_idle_2);

% 3. 线性外推：推算飞控 DShot 0% (0) 到 100% (1) 对应在台架上的真实 PWM 范围
k_slope = (pwm_idle_2 - pwm_idle_1) / (dshot_idle_2 - dshot_idle_1);
b_offset = pwm_idle_1 - k_slope * dshot_idle_1;

pwm_dshot_min = b_offset;               
pwm_dshot_max = k_slope * 1.0 + b_offset; 

fprintf('\n【全行程映射结果】\n');
fprintf('  飞控 DShot 0%%   映射 台架 PWM: %.2f\n', pwm_dshot_min);
fprintf('  飞控 DShot 100%% 映射 台架 PWM: %.2f\n\n', pwm_dshot_max);

% 4. 批量处理所有 CSV，截取有效范围并重写油门比例，输出到新文件夹
csv_files = dir(fullfile(folder_name, '*.csv'));

for k = 1:length(csv_files)
    file_path = fullfile(folder_name, csv_files(k).name);
    fprintf('正在处理: %s\n', csv_files(k).name);
    
    df = readtable(file_path, opts);
    
    % 筛选处于 DShot PWM 映射范围内的行
    valid_rows = df.(pwm_col_name) >= floor(pwm_dshot_min) & df.(pwm_col_name) <= ceil(pwm_dshot_max);
    df_filtered = df(valid_rows, :);
    
    % 根据飞控 DShot 行程重新计算对应的百分比 0~100%
    new_throttle = (df_filtered.(pwm_col_name) - pwm_dshot_min) / (pwm_dshot_max - pwm_dshot_min) * 100;
    
    % 边界收敛
    new_throttle(new_throttle < 0) = 0;
    new_throttle(new_throttle > 100) = 100;
    
    % 覆盖原始油门列
    df_filtered.(thr_col_name) = new_throttle;
    
    % 生成新文件名: 原文件名_mapped.csv，存入新文件夹
    [~, name, ext] = fileparts(csv_files(k).name);
    new_filename = fullfile(out_folder, [name, '_mapped', ext]);
    
    % --- 核心修复：BOM 头 UTF-8 导出法 ---
    
    % 先用标准的 UTF-8 写入文件，保留所有特殊字符
    writetable(df_filtered, new_filename, 'Encoding', 'UTF-8');
    
    % 读取刚生成的文件内容
    fid = fopen(new_filename, 'r', 'n', 'UTF-8');
    content = fread(fid, '*uint8');
    fclose(fid);
    
    % 重新以二进制方式写入，并在开头加上 UTF-8 的 BOM 标记 (EF BB BF)
    fid = fopen(new_filename, 'w');
    fwrite(fid, [239; 187; 191], 'uint8'); % 写入 BOM
    fwrite(fid, content, 'uint8');         % 写入原始内容
    fclose(fid);
    
    fprintf('  -> 已保存 (带BOM): %s\n', fullfile(out_folder, [name, '_mapped', ext]));
end

disp('全部数据映射并截断完成！乱码和特殊符号问题已解决。');