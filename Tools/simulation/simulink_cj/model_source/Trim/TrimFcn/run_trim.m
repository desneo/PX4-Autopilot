function results = run_trim(config)
    T_all = read_trim_params(config.excel_file, config.sheet_name);
    num_cases = height(T_all); 
    
    fprintf('--- 开始执行配平 [Sheet: %s, 模型: %s] ---\n\n', config.sheet_name, config.sim_model);
    
    results = struct();
    d2r = pi / 180; 
    r2d = 180 / pi;
    
    % 开启快速重启，消除 sim() 的编译开销，实现秒级跌代
    set_param(config.sim_model, 'SimulationMode', 'normal'); 
    set_param(config.sim_model, 'FastRestart', 'on'); 
    cleanupObj = onCleanup(@() set_param(config.sim_model, 'FastRestart', 'off'));
        
    for i = 1:num_cases
        fprintf('正在处理第 %d / %d 个工况...\n', i, num_cases);
        params = T_all(i, :);
        
        V_T_target_mps  = params.V_T_target_mps; 
        h_target_m      = params.h_target_m;
        beta_target_deg = params.beta_target_deg;
        
        if strcmp(config.sheet_name, 'steady_glide')
            third_col_val = params.gamma_target_deg; 
            param_col5    = params.phi_dyntarget_deg;
            psidot_target_rps = 0;          
        elseif strcmp(config.sheet_name, 'descending_turn')
            third_col_val = params.gamma_target_deg; 
            param_col5    = params.psidot_target_rps;
            psidot_target_rps = param_col5;
        elseif strcmp(config.sheet_name, 'moment_equilibrium')
            third_col_val = params.alpha_target_deg; 
            param_col5    = params.phi_target_deg;   
            psidot_target_rps = 0;
        else
            error('未知的 sheet_name: %s', config.sheet_name);
        end
        
        % 数据清洗
        if iscell(third_col_val), third_col_val = cell2mat(third_col_val); end
        if ischar(third_col_val) || isstring(third_col_val), third_col_val = str2double(third_col_val); end
        if iscell(param_col5), param_col5 = cell2mat(param_col5); end
        if ischar(param_col5) || isstring(param_col5), param_col5 = str2double(param_col5); end
        
        if strcmp(config.sheet_name, 'moment_equilibrium')
            alpha_guess_deg = third_col_val; 
        else
            alpha_guess_deg = params.alpha_guess_deg; 
            if iscell(alpha_guess_deg), alpha_guess_deg = cell2mat(alpha_guess_deg); end
            if ischar(alpha_guess_deg) || isstring(alpha_guess_deg), alpha_guess_deg = str2double(alpha_guess_deg); end
        end
        
        phi_guess = 0;
        if strcmp(config.sheet_name, 'steady_glide') && ~isnan(param_col5)
            phi_guess = param_col5;
        elseif strcmp(config.sheet_name, 'moment_equilibrium')
            phi_guess = param_col5;
        elseif strcmp(config.sheet_name, 'descending_turn')
            phi_guess = atan(param_col5 * V_T_target_mps / 9.81) * r2d;
        end
        
        % 赋初值 x0 (16维)
        x0 = zeros(16, 1);
        x0(1) = cosd(alpha_guess_deg)*cosd(beta_target_deg)*V_T_target_mps;   
        x0(2) = sind(beta_target_deg)*V_T_target_mps;             
        x0(3) = sind(alpha_guess_deg)*cosd(beta_target_deg)*V_T_target_mps;   
        x0(4:5) = 0; 
        x0(6) = psidot_target_rps;                   
        x0(7) = phi_guess*d2r; 
        x0(8) = params.theta_guess_deg*d2r;                     
        x0(9:11) = 0; 
        x0(12) = -h_target_m;                                
        x0(13) = params.RollCmd_guess; 
        x0(14) = params.PitchCmd_guess;                  
        x0(15) = params.YawCmd_guess;  
        x0(16) = params.ThrustCmd_guess;                               
        
        % 设置物理边界
        lb = -inf(16, 1); ub = inf(16, 1);
        lb(12) = -84000; ub(12) = 0;
        lb(7) = -config.bounds.phi_max_deg*d2r; ub(7) = config.bounds.phi_max_deg*d2r; 
        lb(8) = -config.bounds.theta_max_deg*d2r; ub(8) = config.bounds.theta_max_deg*d2r; 
        lb(13:15) = -1; ub(13:15) = 1; 
        lb(16) = 0; ub(16) = 1;  
        
        % 如果是非转弯，强行锁定 p,q,r 变量
        if strcmp(config.sheet_name, 'steady_glide') || strcmp(config.sheet_name, 'moment_equilibrium')
            lb(4:6) = 0; ub(4:6) = 0;
        end
        % 永远锁定偏航角和水平位置，防止发散
        lb(9:11) = 0; ub(9:11) = 0;
        
        % 声明残差计算匿名函数
        eval_f = @(x) trim_residual_new(x, V_T_target_mps, beta_target_deg, h_target_m, param_col5, third_col_val, config.sheet_name, config.sim_model, psidot_target_rps);
        
        % =========================================================================
        % 核心：完全手写的阻尼牛顿-拉夫逊求解器 (代替 lsqnonlin)
        % =========================================================================
        x_opt = x0;
        tol = 1e-6; % 收敛容差
        max_iter = 50; % 最大迭代次数
        converged = false;
        
        % 智能降维：提取出需要求导的活跃变量索引 (lb 不等于 ub 的变量)
        vars_to_perturb = find(lb ~= ub)';
        
        for iter = 1:max_iter
            F0 = eval_f(x_opt);
            cost0 = sum(F0.^2);
            
            if cost0 < tol
                converged = true;
                break;
            end
            
            % =====================================================================
            % 1. 纯代数计算雅可比矩阵 (Jacobian) - 已升级为中心差分法
            % =====================================================================
            J = zeros(length(F0), 16);
            eps_val = 1e-4; % 步长放大到1e-4，帮助穿透非线性查表的折角
            
            % 仅对活跃变量求导，极大地减少了模型调用次数！
            for v = vars_to_perturb
                % 正向微扰 (加，并防止超越物理上限 ub)
                x_plus = x_opt;
                x_plus(v) = min(x_plus(v) + eps_val, ub(v));
                F_plus = eval_f(x_plus);
                
                % 反向微扰 (减，并防止超越物理下限 lb)
                x_minus = x_opt;
                x_minus(v) = max(x_minus(v) - eps_val, lb(v));
                F_minus = eval_f(x_minus);
                
                % 计算实际差分步长（防止卡在边界处导致分母为 0）
                actual_delta = x_plus(v) - x_minus(v);
                
                if actual_delta > 1e-8
                    % 中心差分计算梯度
                    J(:, v) = (F_plus - F_minus) / actual_delta;
                else
                    J(:, v) = 0;
                end
            end
            
            % 2. 伪逆求解牛顿搜索步长 dX (SVD 防卡死)
            dX = - pinv(J) * F0;
            
            % 3. 回溯线搜索 (Backtracking Line Search) - 核心防爆护城河
            alpha = 1.0;
            step_accepted = false;
            
            while alpha > 1e-4
                x_new = x_opt + alpha * dX;
                % 强制物理限幅
                x_new = max(min(x_new, ub), lb);
                
                F_new = eval_f(x_new);
                cost_new = sum(F_new.^2);
                
                % 如果残差变小，说明这步走对了，接受并进入下一轮
                if cost_new < cost0
                    x_opt = x_new;
                    cost0 = cost_new; % 更新显示用的 cost
                    step_accepted = true;
                    break;
                else
                    % 如果残差变大，说明步子迈大了，步长减半重试
                    alpha = alpha * 0.5; 
                end
            end
            
            if ~step_accepted
                % 如果步长缩到极小依然无法下降，说明陷入了局部极小值
                break;
            end
        end
        
        fval = cost0;
        
        % =========================================================================
        % 后处理与数据保存
        % =========================================================================
        if converged || fval < 1e-3
            results(i).success = true;
            results(i).x_opt = x_opt;
            results(i).fval = fval;
            
            trim_outputs = struct();
            try
                % 提取最终结果的静态输出
                InitCond = struct('RollCmd', x_opt(13), 'PitchCmd', x_opt(14), 'YawCmd', x_opt(15), 'ThrustCmd', x_opt(16));
                ModelInit_VelB     = [x_opt(1); x_opt(2); x_opt(3)];       
                ModelInit_RateB    = [x_opt(4); x_opt(5); x_opt(6)];       
                ModelInit_AngEuler = [x_opt(7), x_opt(8), x_opt(9)];       
                ModelInit_PosE     = [x_opt(10), x_opt(11), x_opt(12)];    
                
                simIn = Simulink.SimulationInput(config.sim_model);
                simIn = simIn.setModelParameter('StopTime', '0'); 
                simIn = simIn.setVariable('Initial_Condition', InitCond);
                simIn = simIn.setVariable('ModelInit_VelB', ModelInit_VelB);
                simIn = simIn.setVariable('ModelInit_RateB', ModelInit_RateB);
                simIn = simIn.setVariable('ModelInit_AngEuler', ModelInit_AngEuler);
                simIn = simIn.setVariable('ModelInit_PosE', ModelInit_PosE);
                try ModelParam_envAltitude = evalin('base', 'ModelParam_envAltitude'); catch, ModelParam_envAltitude = -50; end
                try ModelParam_GPSLatLong = evalin('base', 'ModelParam_GPSLatLong'); catch, ModelParam_GPSLatLong = [40.1540302, 116.2593683]; end
                simIn = simIn.setVariable('ModelParam_envAltitude', ModelParam_envAltitude);
                simIn = simIn.setVariable('ModelParam_GPSLatLong', ModelParam_GPSLatLong);
                simIn = simIn.setVariable('TRIM_MODE', 1);
                
                simOut = sim(simIn);
                
                if ~isempty(simOut.yout)
                    yout_ds = simOut.yout;
                    for k = 1:yout_ds.numElements
                        signalObj = yout_ds.getElement(k);
                        if isa(signalObj, 'Simulink.SimulationData.Signal') && ~isempty(signalObj.BlockPath)
                            blockPathStr = signalObj.BlockPath.getBlock(1);
                            [~, rawPortName, ~] = fileparts(blockPathStr); 
                        else
                            rawPortName = signalObj.Name;
                        end
                        if isempty(rawPortName), rawPortName = sprintf('Unnamed_Outport_%d', k); end
                        cleanPortName = matlab.lang.makeValidName(regexprep(rawPortName, '[<>]', '')); 
                        
                        if isa(signalObj, 'Simulink.SimulationData.Signal')
                            trim_outputs.(cleanPortName) = signalObj.Values.Data(1, :); 
                        elseif isa(signalObj, 'timeseries')
                            trim_outputs.(cleanPortName) = signalObj.Data(1, :); 
                        end
                    end
                end
            catch ME
                warning('提取数据失败:\n%s', ME.getReport());
            end
            
            results(i).trim_outputs = trim_outputs;
            fprintf('  -> 工况 %d 配平成功！(迭代 %d 次, 残差平方和: %.3e)\n', i, iter, fval);
        else
            results(i).success = false;
            results(i).trim_outputs = struct();
            warning('  -> 工况 %d 配平未收敛 (最终残差: %.3e)。\n', i, fval);
        end
    end
end

% =========================================================================
% 本地残差函数：100% 使用你原版无损的物理逻辑
% =========================================================================
function F = trim_residual_new(x_trim, V_T_target_mps, beta_target_deg, h_m, param_col5, third_col_val, trim_mode, sim_model_name, psidot_target_rps)
    try InitCond = evalin('base', 'Initial_Condition'); catch, InitCond = struct(); end
    InitCond.RollCmd   = x_trim(13);
    InitCond.PitchCmd  = x_trim(14);
    InitCond.YawCmd    = x_trim(15);
    InitCond.ThrustCmd = x_trim(16);
    
    ModelInit_VelB     = [x_trim(1); x_trim(2); x_trim(3)];
    ModelInit_RateB    = [x_trim(4); x_trim(5); x_trim(6)];
    ModelInit_AngEuler = [x_trim(7), x_trim(8), x_trim(9)]; 
    ModelInit_PosE     = [x_trim(10), x_trim(11), x_trim(12)];
    
    try ModelParam_envAltitude = evalin('base', 'ModelParam_envAltitude'); catch, ModelParam_envAltitude = -50; end
    try ModelParam_GPSLatLong = evalin('base', 'ModelParam_GPSLatLong'); catch, ModelParam_GPSLatLong = [40.1540302, 116.2593683]; end
    
    in = Simulink.SimulationInput(sim_model_name);
    in = in.setModelParameter('StopTime', '0');
    in = in.setVariable('Initial_Condition', InitCond);
    in = in.setVariable('ModelInit_VelB', ModelInit_VelB);
    in = in.setVariable('ModelInit_RateB', ModelInit_RateB);
    in = in.setVariable('ModelInit_AngEuler', ModelInit_AngEuler);
    in = in.setVariable('ModelInit_PosE', ModelInit_PosE);
    in = in.setVariable('ModelParam_envAltitude', ModelParam_envAltitude);
    in = in.setVariable('ModelParam_GPSLatLong', ModelParam_GPSLatLong);
    
    % 最关键的一步：保持你原版的沙盒路由逻辑
    in = in.setVariable('TRIM_MODE', 1);
    
    simOut = sim(in);
    yout_ds = simOut.yout;
    
    function val = get_port_val(port_name)
        try
            element = yout_ds.getElement(['<', port_name, '>']);
            if isa(element, 'Simulink.SimulationData.Signal'), val = element.Values.Data(1);
            elseif isa(element, 'timeseries'), val = element.Data(1);
            else, val = element(1); end
        catch
            element = yout_ds.getElement(port_name);
            if isa(element, 'Simulink.SimulationData.Signal'), val = element.Values.Data(1);
            else, val = element(1); end
        end
    end
    V_T_current   = get_port_val('V_TAS_mps'); 
    if isnan(V_T_current), V_T_current = sqrt(x_trim(1)^2 + x_trim(2)^2 + x_trim(3)^2); end
    beta_current  = get_port_val('beta_deg');
    gamma_current = get_port_val('gamma_n_deg');
    h_current     = get_port_val('h_m');
    alpha_current = get_port_val('alpha_deg');
    
    p = x_trim(4); q = x_trim(5); r = x_trim(6);
    theta = x_trim(8);
    phi_current = x_trim(7) * (180/pi);
    
    target_names = {'u_b_dot', 'v_b_dot', 'w_b_dot', 'p_b_dot', 'q_b_dot', 'r_b_dot'};
    dx = zeros(6, 1);
    for k = 1:6
        dx(k) = get_port_val(target_names{k});
    end
    
    val_velocity   = V_T_current - V_T_target_mps;
    val_beta       = beta_current - beta_target_deg;
    val_altitude   = h_current - h_m;
    
    if strcmp(trim_mode, 'steady_glide')
        phi_dyntarget_deg  = param_col5;    
        gamma_target_deg   = third_col_val; 
        F_kin = [val_velocity; val_beta; p; q; r; gamma_current - gamma_target_deg; val_altitude];
        if ~isnan(phi_dyntarget_deg), F_kin = [F_kin; phi_current - phi_dyntarget_deg]; end
        F_dyn = [dx(1:3); sqrt(10)*dx(4:6)]; 
        
    elseif strcmp(trim_mode, 'descending_turn')            
        gamma_target_deg   = third_col_val; 
        val_roll_rate  = p - (-psidot_target_rps * sin(theta)); 
        val_pitch_rate = q - (psidot_target_rps * sin(x_trim(7)) * cos(theta));
        val_yaw_rate   = r - (psidot_target_rps * cos(x_trim(7)) * cos(theta));
        F_kin = [val_velocity; val_beta; val_altitude; gamma_current - gamma_target_deg; val_roll_rate; val_pitch_rate; val_yaw_rate];
        F_dyn = [sqrt(100) * dx(1:3); sqrt(1000) * dx(4:6)];
        
    elseif strcmp(trim_mode, 'moment_equilibrium')
        F_kin = [val_velocity; val_beta; alpha_current - third_col_val; phi_current - param_col5; p; q; r; val_altitude]; 
        F_dyn = [sqrt(100) * dx(4:6)];
    end
    
    F_pad = [x_trim(9); x_trim(10); x_trim(11)];
    F = [F_kin; F_dyn; F_pad]; 

    if any(isnan(F)) || any(isinf(F))
        F(isnan(F) | isinf(F)) = 1e6; % 将崩溃的数值强制转为巨大的残差惩罚
    end
end