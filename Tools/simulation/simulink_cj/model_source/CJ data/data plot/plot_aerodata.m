function plot_aerodata(tables_cell)
    % PLOT_DATA 自动识别自变量与图例，前置变量名美化，图例自动避让
    %
    % 语法:
    %   plot_data({V5B0, V20B0, V40B0})

    % 1. 配置输出路径为当前函数脚本所在的文件夹
    [out_dir, ~, ~] = fileparts(mfilename('fullpath'));
    
    num_tables = length(tables_cell);
    if num_tables == 0
        error('输入的 tables_cell 为空。');
    end

    % ================= 核心：自动识别维度逻辑 =================
    all_conds = {'RPM1', 'RPM2', 'RPM3', 'RPM4', 'V_mps', 'alpha_deg', 'beta_deg'};
    tb1 = tables_cell{1};
    available_conds = intersect(all_conds, tb1.Properties.VariableNames, 'stable');
    
    % 寻找横坐标变量 (在单张表内部发生变化的变量)
    x_var = '';
    fixed_conds = {};
    for i = 1:length(available_conds)
        var = available_conds{i};
        if length(unique(tb1.(var))) > 1
            x_var = var;
        else
            fixed_conds{end+1} = var;
        end
    end
    
    if isempty(x_var)
        error('未能自动识别出横坐标（即表中数值发生变化的自变量）。');
    end

    % 寻找图例变量 (在多张表之间发生变化的固定变量)
    fixed_vals = zeros(num_tables, length(fixed_conds));
    for i = 1:num_tables
        for j = 1:length(fixed_conds)
            fixed_vals(i, j) = tables_cell{i}.(fixed_conds{j})(1);
        end
    end
    
    legend_vars = {};
    for j = 1:length(fixed_conds)
        if length(unique(fixed_vals(:, j))) > 1
            legend_vars{end+1} = fixed_conds{j};
        end
    end
    
    % 容错降级：如果完全没有跨表变量，退而求其次
    use_generic_legend = false;
    if isempty(legend_vars)
        if ~isempty(fixed_conds)
            legend_vars = fixed_conds; 
        else
            use_generic_legend = true; 
        end
    end

    % ================= 前置步骤：清洗与美化变量名 =================
    % 定义清洗函数 (去掉 _deg 和 _mps)
    get_nice_name = @(raw) strrep(strrep(raw, '_deg', ''), '_mps', '');
    
    % 提前洗好横坐标名字
    nice_x_var = get_nice_name(x_var); 
    
    % 提前洗好图例名字数组
    nice_legend_vars = cellfun(get_nice_name, legend_vars, 'UniformOutput', false);

    % ================= 生成 Legend 标签与文件名 =================
    legend_labels = cell(1, num_tables);
    if use_generic_legend
        for i = 1:num_tables
            legend_labels{i} = sprintf('Data %d', i);
        end
        legend_name_part = 'All';
    else
        for i = 1:num_tables
            str_parts = cell(1, length(legend_vars));
            for k = 1:length(legend_vars)
                nice_var = nice_legend_vars{k}; % 直接调用洗好的名字 (展示用)
                raw_var = legend_vars{k};       % 调用原始名字 (取数据用)
                val = tables_cell{i}.(raw_var)(1);
                str_parts{k} = sprintf('%s=%g', nice_var, val);
            end
            legend_labels{i} = strjoin(str_parts, ', ');
        end
        % 文件名拼接直接使用洗好的数组
        legend_name_part = strjoin(nice_legend_vars, '_');
    end
    % ========================================================
    
    % 自动生成导出的 PDF 文件名及完整路径
    final_pdf_name = sprintf('Aero_%s_by_%s.pdf', nice_x_var, legend_name_part);
    final_pdf_path = fullfile(out_dir, final_pdf_name);
    
    if exist(final_pdf_path, 'file')
        delete(final_pdf_path);
    end

    % 横坐标显示文本优化 (仍利用原始 x_var 判断，防止丢失单位信息)
    switch x_var
        case 'alpha_deg'
            x_label_str = 'Angle of Attack \alpha (deg)';
        case 'beta_deg'
            x_label_str = 'Sideslip Angle \beta (deg)';
        case 'V_mps'
            x_label_str = 'Airspeed V (m/s)';
        otherwise
            x_label_str = x_var;
    end

    var_names = {'D(N)', 'Y(N)', 'L(N)', 'Mx(Nm)', 'My(Nm)', 'Mz(Nm)', ...
                 'CD', 'CY', 'CL', 'Cl', 'Cm', 'Cn'};
    y_labels = {'Drag D (N)', 'Side Force Y (N)', 'Lift L (N)', ...
                'Roll Moment Mx (Nm)', 'Pitch Moment My (Nm)', 'Yaw Moment Mz (Nm)', ...
                'Drag Coef C_D', 'Side Force Coef C_Y', 'Lift Coef C_L', ...
                'Roll Moment Coef C_l', 'Pitch Moment Coef C_m', 'Yaw Moment Coef C_n'};

    colors = lines(num_tables); 
    markers = {'o', 's', '^', 'd', 'v', 'p', 'h', 'x', '+', '*'};

    disp(['输出路径: ', out_dir]);
    disp(['即将绘制横坐标: ', nice_x_var, '，分类依据: ', legend_name_part]);
    disp(['输出文件名: ', final_pdf_name]);
    disp('正在生成并导出气动曲线图...');
    
    for i = 1:12
        current_var = var_names{i};
        
        fig = logo_fig('Name', current_var, 'Color', 'w', 'Visible', 'off');
        hold on; grid on;
        
        for j = 1:num_tables
            tb = tables_cell{j};
            
            if any(strcmp(tb.Properties.VariableNames, x_var)) && ...
               any(strcmp(tb.Properties.VariableNames, current_var))
           
                x_data = tb.(x_var); % 提取数据依然用原始变量名
                y_data = tb.(current_var); 
                
                current_marker = markers{mod(j-1, length(markers)) + 1};
                plot(x_data, y_data, '-o', ...
                    'Color', colors(j,:), ...
                    'Marker', current_marker, ...
                    'LineWidth', 1.5, ...
                    'MarkerSize', 6, ...
                    'MarkerFaceColor', 'w');
            end
        end
        
        xlabel(x_label_str, 'FontWeight', 'bold');
        ylabel(y_labels{i}, 'FontWeight', 'bold');
        
        % 图例位置自动避让
        legend(legend_labels, 'Location', 'best', 'Interpreter', 'none');
        
        title(['Aero Characteristics: ', current_var], 'Interpreter', 'none');
        
        if i == 1
            exportgraphics(fig, final_pdf_path, 'ContentType', 'vector');
        else
            exportgraphics(fig, final_pdf_path, 'ContentType', 'vector', 'Append', true);
        end
        
        close(fig); 
    end
    
    disp(['全部 12 张图绘制完毕！合并的 PDF 文件已保存至: ', final_pdf_path]);
end