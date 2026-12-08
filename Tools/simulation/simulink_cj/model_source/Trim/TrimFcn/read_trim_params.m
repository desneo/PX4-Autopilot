function T_all = read_trim_params(excel_filename, trim_mode)
    % --- 1. 自动定位 Excel 文件绝对路径 ---
    % 获取当前 read_trim_params.m 函数所在的绝对路径 (.../Trim/TrimFcn)
    current_func_dir = fileparts(mfilename('fullpath'));
    
    % 退回上一级并进入 TrimDef 文件夹，拼接出 Excel 的完整绝对路径
    excel_full_path = fullfile(current_func_dir, '..', 'TrimDef', excel_filename);

    % --- 2. 检查文件是否存在 ---
    if ~isfile(excel_full_path)
        error('未找到 Excel 文件: %s\n请检查文件是否存在。', excel_full_path);
    end
    
    % --- 3. 读取数据 ---
    try
        % 创建导入选项并强制保留原表头名称（防止出现 Var1, Var2）
        opts = detectImportOptions(excel_full_path, 'Sheet', trim_mode);
        opts.VariableNamingRule = 'preserve';
        
        % 读取整个 Sheet 的所有行
        T_all = readtable(excel_full_path, opts);
        
    catch ME
        error('读取 Sheet "%s" 失败。请检查 Sheet 名称是否拼写正确。\n错误信息: %s', trim_mode, ME.message);
    end
    
    if height(T_all) < 1
        error('Sheet "%s" 中没有找到有效的数据行。', trim_mode);
    end
end