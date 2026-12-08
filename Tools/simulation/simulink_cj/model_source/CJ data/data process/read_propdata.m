function result_data = read_propdata(file_name, sheet_name, D, rho, varargin)
    % READ_PROPDATA 严格提取螺旋桨动力数据，并计算无量纲系数 (J, Ct, Cm)
    % 
    % 输入参数:
    %   file_name  - Excel 文件路径 (例如 'data.xlsx')
    %   sheet_name - Sheet 名称 (例如 '15x10动力数据_-5~65米每秒')
    %   D          - 螺旋桨直径 (m)
    %   rho        - 空气密度 (kg/m^3)
    
    % 1. 读取指定 Excel 文件和 Sheet
    try
        opts = detectImportOptions(file_name, 'Sheet', sheet_name);
        opts.VariableNamingRule = 'preserve'; 
        df = readtable(file_name, opts, 'Sheet', sheet_name);
    catch ME
        error('读取文件失败。错误信息: %s', ME.message);
    end
    
    % 校验输入是否为键值对
    if mod(length(varargin), 2) ~= 0
        error('过滤条件输入错误。必须是成对的 "表头名称" 和 "数值"，例如: ''V(m/s)'', 10');
    end
    
    mask = true(height(df), 1);
    tol = 1e-5; 
    
    % 2. 循环解析过滤条件并进行数据筛选 (严格精确匹配)
    for i = 1:2:length(varargin)
        col_name = varargin{i};
        val = varargin{i+1};
        
        if any(strcmp(df.Properties.VariableNames, col_name))
            col_data = df.(col_name);
            if isnumeric(col_data) && isnumeric(val)
                mask = mask & (abs(col_data - val) < tol);
            else
                if isstring(val) || ischar(val)
                    mask = mask & strcmp(string(col_data), string(val));
                else
                    mask = mask & (col_data == val);
                end
            end
        else
            warning('数据表中不存在表头 "%s"，已忽略该筛选条件。', col_name);
        end
    end
    filtered_df = df(mask, :);
    
    % ================= 提取自变量和目标动力列 =================
    
    % 根据您的实际表头提取存在的自变量
    all_conds = {'V(m/s)', 'RPM'};
    existing_conds = intersect(all_conds, filtered_df.Properties.VariableNames, 'stable');
    
    % 目标力与力矩列 (严格匹配包含特殊字符的表头)
    target_cols = {'T(N)', 'M(N·m)','P(W)'}; 
    missing_cols = setdiff(target_cols, filtered_df.Properties.VariableNames);
    if ~isempty(missing_cols)
        error('缺少目标动力数据列: %s。请检查表头拼写。', strjoin(missing_cols, ', '));
    end
    
    % 拼接并提取列
    final_cols = [existing_conds, target_cols];
    result_data = filtered_df(:, final_cols);
    
    % ================= 动力系数计算与追加 =================
    
    % 获取速度 V
    V = result_data.('V(m/s)');
    
    % 获取转速并转换为转/秒 (n)
    n = result_data.RPM / 60;
    n(n == 0) = eps; % 防止除以零
    
    % 计算无量纲系数
    % J = V / (n * D)
    result_data.J = V ./ (n * D);
    
    % Ct = T / (rho * n^2 * D^4)
    result_data.Ct = result_data.('T(N)') ./ (rho .* (n.^2) .* (D^4));
    
    % Cm = M / (rho * n^2 * D^5)
    result_data.Cm = result_data.('M(N·m)') ./ (rho .* (n.^2) .* (D^5));

    % Cp = P / (rho * n^3 * D^5)
    result_data.Cp = result_data.('P(W)') ./ (rho .* (n.^3) .* (D^5));
end