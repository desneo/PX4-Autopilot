function plot_propdata(tables_cell, x_var)
    % PLOT_PROPDATA 根据指定的横坐标绘制拉力、扭矩及其无量纲系数
    %
    % 语法示例:
    %   plot_propdata({tb_V5, tb_V10, tb_V15}, 'J')
    
    % 1. 配置输出路径为当前函数脚本所在的文件夹
    [out_dir, ~, ~] = fileparts(mfilename('fullpath'));
    
    num_tables = length(tables_cell);
    if num_tables == 0
        error('输入的 tables_cell 为空。');
    end
    
    % ================= 提取图例 =================
    % 尝试识别速度表头名
    v_col_name = '';
    candidate_v_names = {'V(m/s)', 'V_mps', 'V'};
    tb1 = tables_cell{1};
    for i = 1:length(candidate_v_names)
        if any(strcmp(tb1.Properties.VariableNames, candidate_v_names{i}))
            v_col_name = candidate_v_names{i};
            break;
        end
    end
    
    if isempty(v_col_name)
        warning('未找到速度列，图例将使用默认编号。');
        use_generic_legend = true;
        legend_var_clean = 'Data';
    else
        use_generic_legend = false;
        % 清洗变量名用于生成文件名，把类似 V(m/s) 或 V_mps 清洗成干净的 V
        legend_var_clean = strrep(strrep(v_col_name, '(m/s)', ''), '_mps', ''); 
    end
    
    legend_labels = cell(1, num_tables);
    for i = 1:num_tables
        if use_generic_legend
            legend_labels{i} = sprintf('Data %d', i);
        else
            % 提取每张表第一个速度值作为该组数据的图例显示文本
            val = tables_cell{i}.(v_col_name)(1);
            legend_labels{i} = sprintf('V = %g m/s', val);
        end
    end
    
    % ================= 绘图参数配置 =================
    var_names = {'T(N)', 'M(N·m)', 'P(W)', 'Ct', 'Cm', 'Cp'};
    y_labels = {'Thrust T (N)', 'Torque M (N·m)', 'Power P (W)',...
                'Thrust Coefficient C_T', 'Torque Coefficient C_M', 'Power Coefficient C_P'};
    
    switch x_var
        case 'J'
            x_label_str = 'Advance Ratio J';
        case 'RPM'
            x_label_str = 'Propeller Speed (RPM)';
        otherwise
            x_label_str = x_var;
    end
    
    % ================= 【修改点】自动生成导出的 PDF 文件名 =================
    % 格式：Prop_横坐标_by_图例.pdf (例如：Prop_J_by_V.pdf)
    final_pdf_name = sprintf('Prop_%s_by_%s.pdf', x_var, legend_var_clean);
    final_pdf_path = fullfile(out_dir, final_pdf_name);
    
    if exist(final_pdf_path, 'file')
        delete(final_pdf_path);
    end
    
    colors = lines(num_tables); 
    markers = {'o', 's', '^', 'd', 'v', 'p', 'h', 'x', '+', '*'};
    
    disp(['输出路径: ', out_dir]);
    disp(['即将绘制横坐标: ', x_var]);
    disp(['输出文件名: ', final_pdf_name]);
    disp('正在生成并导出动力曲线图...');
    
    % ================= 循环绘图 =================
    for i = 1:length(var_names)
        current_var = var_names{i};
        
        fig = figure('Name', current_var, 'Color', 'w', 'Visible', 'off');
        hold on; grid on;
        
        plot_valid = false;
        
        for j = 1:num_tables
            tb = tables_cell{j};
            
            if any(strcmp(tb.Properties.VariableNames, x_var)) && ...
               any(strcmp(tb.Properties.VariableNames, current_var))
           
                x_data = tb.(x_var); 
                y_data = tb.(current_var); 
                
                current_marker = markers{mod(j-1, length(markers)) + 1};
                plot(x_data, y_data, '-o', ...
                    'Color', colors(j,:), ...
                    'Marker', current_marker, ...
                    'LineWidth', 1.5, ...
                    'MarkerSize', 6, ...
                    'MarkerFaceColor', 'w');
                
                plot_valid = true;
            else
                warning('表 %d 中缺少列 "%s" 或 "%s"', j, x_var, current_var);
            end
        end
        
        if plot_valid
            xlabel(x_label_str, 'FontWeight', 'bold');
            ylabel(y_labels{i}, 'FontWeight', 'bold');
            
            legend(legend_labels, 'Location', 'best', 'Interpreter', 'none');
            title(['Propeller Dynamics: ', current_var], 'Interpreter', 'none');
            
            if i == 1
                exportgraphics(fig, final_pdf_path, 'ContentType', 'vector');
            else
                exportgraphics(fig, final_pdf_path, 'ContentType', 'vector', 'Append', true);
            end
        end
        
        close(fig); 
    end
    
    disp(['全部 4 张图绘制完毕！合并的 PDF 文件已保存至: ', final_pdf_path]);
end