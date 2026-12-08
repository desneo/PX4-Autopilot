function trimplot(results, config, plotdef_file)
% TRIMPLOT 根据外部 Excel 表格定义，绘制多工况下的趋势图（支持 A阵、B阵、输出端口等），并输出为多页 PDF
    % ================= 核心路径定位 =================
    func_dir = fileparts(mfilename('fullpath'));
    trim_dir = fileparts(func_dir);
    
    if nargin < 3
        plotdef_file = fullfile(trim_dir, 'TrimDef', 'PlotDef.xlsx'); 
    end
    num_cases = length(results);
    if num_cases < 2
        warning('工况数量少于2个，绘制趋势图意义不大。');
    end
    
    % 2. 读取绘图定义表格
    try
        plotTable = readtable(plotdef_file);
    catch ME
        error('无法读取定义文件 "%s"。请检查文件是否存在，或是否在 Excel 中被独占打开。\n报错信息: %s', plotdef_file, ME.message);
    end
    
    if ~ismember('x_Var', plotTable.Properties.VariableNames) || ~ismember('y_Var', plotTable.Properties.VariableNames)
        error('表格中必须包含 "x_Var" 和 "y_Var" 两列标题，请检查表头拼写。');
    end
    
    % 3. 自动生成 PDF 文件名
    dateStr = char(datetime('now', 'Format', 'yyyyMMdd'));
    
    if isfield(config, 'sheet_name')
        sheetName = config.sheet_name;
    else
        sheetName = 'UnknownSheet';
    end
    
    output_dir = fullfile(trim_dir, 'TrimPlot');
    if ~exist(output_dir, 'dir')
        mkdir(output_dir);
    end
    
    pdf_filename = fullfile(output_dir, sprintf('Trimplot_%s_%s.pdf', sheetName, dateStr));
    
    if exist(pdf_filename, 'file')
        delete(pdf_filename);
    end
    
    % 状态量字符定义
    states = {'u', 'v', 'w', 'p', 'q', 'r', '\phi', '\theta', '\psi', 'x', 'y', 'z'};
    
    % 尝试从模型中动态获取输入通道的真实名称
    input_names = {'Control_1', 'Control_2', 'Control_3', 'Control_4'};
    try
        in_ports = find_system(config.sim_model, 'SearchDepth', 1, 'BlockType', 'Inport');
        if ~isempty(in_ports)
            port_nums = cellfun(@(p) str2double(get_param(p, 'Port')), in_ports);
            [~, sort_idx] = sort(port_nums);
            input_names = get_param(in_ports(sort_idx), 'Name');
        end
    catch
    end
    
    num_plots = height(plotTable);
    disp(['-> 成功读取画图配置表，共发现 ', num2str(num_plots), ' 张图表定义。']);
    disp(['-> 正在后台生成并合并至: ', pdf_filename]);
    
    % 4. 按照表格定义，逐行生成图表
    for p = 1:num_plots
        x_var_name = strtrim(char(string(plotTable.x_Var(p))));
        y_var_name = strtrim(char(string(plotTable.y_Var(p))));
        
        if isempty(x_var_name) || isempty(y_var_name)
            continue;
        end
        
        x_vals = [];
        y_vals = [];
        
        for i = 1:num_cases
            if ~results(i).success
                continue;
            end
            
            % --- 提取横坐标 (X) ---
            curr_x = local_extract_value(results(i), x_var_name);
            if isnan(curr_x)
                warning('第 %d 行: 工况 %d 找不到横坐标变量 "%s"，该数据点将空缺。', p, i, x_var_name);
                continue;
            end
            
            % --- 提取纵坐标 (Y) ---
            curr_y = NaN;
            y_upper = upper(y_var_name);
            
            % 【核心修复】：使用正则表达式，只有严格由 A+两个数字（如A12）或 B+数字（如B13）组成的，才会被当做矩阵解析！
            is_A_matrix = ~isempty(regexp(y_upper, '^A\d{2}$', 'once'));
            is_B_matrix = ~isempty(regexp(y_upper, '^B\d{2,}$', 'once'));
            
            if is_A_matrix
                row = str2double(y_var_name(2));
                col = str2double(y_var_name(3));
                if isfield(results(i), 'A') && ~isempty(results(i).A) && size(results(i).A, 1) >= row && size(results(i).A, 2) >= col
                    curr_y = results(i).A(row, col);
                end
                
            elseif is_B_matrix
                row = str2double(y_var_name(2));
                col = str2double(y_var_name(3:end)); 
                if isfield(results(i), 'B') && ~isempty(results(i).B) && size(results(i).B, 1) >= row && size(results(i).B, 2) >= col
                    curr_y = results(i).B(row, col);
                end
                
            else
                % 其他所有常规变量（alpha_deg, beta_deg, ThrustCmd 等全走这里）
                curr_y = local_extract_value(results(i), y_var_name);
            end
            
            if isnan(curr_y)
                continue; 
            end
            
            x_vals(end+1) = curr_x;
            y_vals(end+1) = curr_y;
        end
        
        if isempty(x_vals) || isempty(y_vals)
            disp(['-> 第 ', num2str(p), ' 行: 变量组合 (', x_var_name, ', ', y_var_name, ') 数据为空，跳过绘图。']);
            continue;
        end
        
        % --- 开始绘图 ---
        fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 800, 600]);
        
        plot(x_vals, y_vals, '-o', 'LineWidth', 1.5, 'MarkerSize', 6, 'MarkerFaceColor', 'b');
        grid on;
        
        xlabel(x_var_name, 'Interpreter', 'none', 'FontSize', 14);
        
        % 纵坐标标签与标题逻辑同步应用正则判定
        if is_A_matrix
            row = str2double(y_var_name(2));
            col = str2double(y_var_name(3));
            ylabel(['$A_{', num2str(row), num2str(col), '}$'], 'Interpreter', 'latex', 'FontSize', 16);
            if row <= length(states) && col <= length(states)
                title(['$\partial \dot{', states{row}, '} / \partial ', states{col}, '$'], 'Interpreter', 'latex', 'FontSize', 16);
            else
                title(['$\partial \dot{x}_{', num2str(row), '} / \partial x_{', num2str(col), '}$'], 'Interpreter', 'latex', 'FontSize', 16);
            end
            
        elseif is_B_matrix
            row = str2double(y_var_name(2));
            col = str2double(y_var_name(3:end));
            ylabel(['$B_{', num2str(row), num2str(col), '}$'], 'Interpreter', 'latex', 'FontSize', 16);
            
            if col <= length(input_names)
                in_name_str = strrep(input_names{col}, '_', '\_' );
            else
                in_name_str = sprintf('Control_{%d}', col);
            end
            
            if row <= length(states)
                title(['$\partial \dot{', states{row}, '} / \partial \mathrm{', in_name_str, '}$'], 'Interpreter', 'latex', 'FontSize', 16);
            else
                title(['$\partial \dot{x}_{', num2str(row), '} / \partial \mathrm{', in_name_str, '}$'], 'Interpreter', 'latex', 'FontSize', 16);
            end
            
        else
            ylabel(y_var_name, 'Interpreter', 'none', 'FontSize', 14);
            title([y_var_name, ' vs ', x_var_name], 'Interpreter', 'none', 'FontSize', 16);
        end
        
        exportgraphics(fig, pdf_filename, 'Append', true, 'ContentType', 'vector');
        close(fig);
    end
    
    disp('-> 图表已全部生成并合并完毕！');
end

% ==================== 辅助子函数：严格精准取值（区分大小写） ====================
function val = local_extract_value(res_struct, var_name)
    val = NaN;
    var_name = strtrim(var_name); 
    
    % 1. 优先从 trim_outputs 结构体中精确查找
    if isfield(res_struct, 'trim_outputs') && isstruct(res_struct.trim_outputs)
        if isfield(res_struct.trim_outputs, var_name)
            val = res_struct.trim_outputs.(var_name);
            return;
        end
    end
    
    % 2. 其次从 results 根节点精确查找
    if isfield(res_struct, var_name)
        val = res_struct.(var_name);
        return;
    end
end