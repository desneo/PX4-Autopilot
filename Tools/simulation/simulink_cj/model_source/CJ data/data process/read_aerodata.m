function result_data = read_aerodata(file_name, sheet_name, S, b, c, rho, varargin)
    % READ_AERODATA 严格提取气动数据，并计算无量纲气动系数 (CD, CY, CL, Cl, Cm, Cn)
    % 
    % 输入参数:
    %   file_name  - Excel 文件路径 (例如 'data.xlsx')
    %   sheet_name - Sheet 名称 (例如 'V5-80_alpha10-120')
    %   S          - 参考面积 (m^2)
    %   b          - 翼展 (m)
    %   c          - 平均气动弦长 (m)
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
        error('过滤条件输入错误。必须是成对的 "表头名称" 和 "数值"，例如: ''alpha_deg'', 10');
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
    
    % ================= 提取自变量和目标气动列 =================
    
    % 根据机身实际表头提取存在的自变量（兼容多旋翼或常规机身工况常见的自变量）
    all_conds = {'RPM1', 'RPM2', 'RPM3', 'RPM4', 'V_mps', 'alpha_deg', 'beta_deg'};
    existing_conds = intersect(all_conds, filtered_df.Properties.VariableNames, 'stable');
    
    % 目标力与力矩列 (严格匹配你表格中带括号的表头)
    target_cols = {'D(N)', 'Y(N)', 'L(N)', 'Mx(Nm)', 'My(Nm)', 'Mz(Nm)'}; 
    missing_cols = setdiff(target_cols, filtered_df.Properties.VariableNames);
    if ~isempty(missing_cols)
        error('缺少目标气动数据列: %s。请检查表头拼写。', strjoin(missing_cols, ', '));
    end
    
    % 拼接并提取列
    final_cols = [existing_conds, target_cols];
    result_data = filtered_df(:, final_cols);
    
    % ================= 气动系数计算与追加 =================
    
    % 获取速度 V 用于计算动压
    if any(strcmp(result_data.Properties.VariableNames, 'V_mps'))
        V = result_data.('V_mps');
    else
        error('表中未找到 "V_mps" 列，无法计算动压。');
    end
    
    % 计算动压 q
    q = 0.5 * rho * (V .^ 2);
    q(q == 0) = eps; % 防止除以零
    
    % 计算无量纲气动系数 (保持和你的 prop 结构完全一样的赋值方式)
    result_data.CD = result_data.('D(N)') ./ (q * S);
    result_data.CY = result_data.('Y(N)') ./ (q * S);
    result_data.CL = result_data.('L(N)') ./ (q * S);
    result_data.Cl = result_data.('Mx(Nm)') ./ (q * S * b);
    result_data.Cm = result_data.('My(Nm)') ./ (q * S * c);
    result_data.Cn = result_data.('Mz(Nm)') ./ (q * S * b);
end