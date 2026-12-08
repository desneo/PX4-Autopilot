% EXPORT_OUTPUT_NAMES 自动提取 Simulink 模型顶层输出端口名称并导出至 Excel

% 定义你的模型名称 (不带后缀)
model_name = 'Test'; 

disp(['-> 正在加载模型: ', model_name]);
if ~bdIsLoaded(model_name)
    load_system(model_name);
end

% 查找顶层的所有 Outport 模块
out_blocks = find_system(model_name, 'SearchDepth', 1, 'BlockType', 'Outport');

if isempty(out_blocks)
    error('未在模型 "%s" 的顶层找到任何 Outport 模块。', model_name);
end

% 提取端口号与名称
port_nums = cellfun(@(p) str2double(get_param(p, 'Port')), out_blocks);
port_names = get_param(out_blocks, 'Name');

% 清理名称中常见的换行符，防止破坏 Excel 格式
port_names = strrep(port_names, char(10), ' ');
port_names = strrep(port_names, char(13), '');

% 按照 Simulink 端口号严格排序 (这与线性化后 C 阵的行顺序一致)
[sorted_nums, sort_idx] = sort(port_nums);
sorted_names = port_names(sort_idx);

% 【关键修复】：使用 (:) 强制将两个变量转换为列向量，彻底杜绝维度冲突报错
output_table = table(sorted_nums(:), sorted_names(:), ...
    'VariableNames', {'Port_Number', 'Output_Name'});

% 定位目标文件夹 Trim/tool
target_dir = fullfile(pwd, 'Trim', 'tool');
if ~exist(target_dir, 'dir')
    mkdir(target_dir);
end

% 拼接完整路径并导出
excel_file = fullfile(target_dir, 'OutputNames.xlsx');
writetable(output_table, excel_file);

disp('---------- 端口提取完成 ----------');
fprintf('-> 共提取 %d 个输出端口。\n', height(output_table));
fprintf('-> 表格已保存至: %s\n', excel_file);