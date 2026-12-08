function out_table = interp_aero_table(in_table, target_alphas, alpha_var_name, const_vals)
% INTERP_AERO_TABLE 对气动数据表进行一维插值
%
% 输入参数:
%   in_table       - 原始气动数据 table
%   target_alphas  - 需要插值的新自变量向量 (如 alpha)
%   alpha_var_name - 自变量对应的列名字符串 (默认: 'alpha_deg')
%   const_vals     - 结构体，包含需要保持常数的列名和值 (可选)
%
% 输出参数:
%   out_table      - 插值后的新 table

    % 处理默认参数
    if nargin < 3 || isempty(alpha_var_name)
        alpha_var_name = 'alpha_deg';
    end
    if nargin < 4
        const_vals = struct(); % 默认为空结构体
    end

    % 1. 提取旧的自变量向量
    if ~ismember(alpha_var_name, in_table.Properties.VariableNames)
        error('Table 中找不到指定的自变量列: %s', alpha_var_name);
    end
    alpha_old = in_table.(alpha_var_name);
    
    % 2. 转换为纯数值矩阵
    data_old = table2array(in_table);
    
    % 3. 对所有列执行一维插值 (气动数据默认使用 'pchip' 以保证平滑且无过冲)
    data_new = interp1(alpha_old, data_old, target_alphas, 'pchip');
    
    % 4. 转换回 table 并继承原有变量名
    out_table = array2table(data_new, 'VariableNames', in_table.Properties.VariableNames);
    
    % 5. 修正已知常数列，消除浮点误差
    fields = fieldnames(const_vals);
    for i = 1:length(fields)
        col_name = fields{i};
        if ismember(col_name, out_table.Properties.VariableNames)
            out_table.(col_name)(:) = const_vals.(col_name);
        else
            warning('尝试修正的常数列 %s 不在 Table 中', col_name);
        end
    end
end