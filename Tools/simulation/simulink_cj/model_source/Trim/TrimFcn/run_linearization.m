function results = run_linearization(results, config)
    disp('---------- 开始计算系统状态空间矩阵 (全黑盒数值中心差分法) ----------');
    
    desired_state_names = {
        'u_b_mps'; 'v_b_mps'; 'w_b_mps'; ...
        'p_b_rps'; 'q_b_rps'; 'r_b_rps'; ...
        'phi_rad'; 'theta_rad'; 'psi_rad'; ...
        'x_n_m'; 'y_n_m'; 'z_n_m'
    };
    
    % 开启快速重启以加速成百上千次的 0 秒微仿真
    set_param(config.sim_model, 'SimulationMode', 'normal'); 
    set_param(config.sim_model, 'FastRestart', 'on'); 
    cleanupObj = onCleanup(@() set_param(config.sim_model, 'FastRestart', 'off'));

    for i = 1:length(results)
        if ~results(i).success
            warning('工况 %d 配平失败，跳过该工况的线性化。', i);
            results(i).A = []; results(i).B = []; results(i).C = []; results(i).D = []; results(i).sys = [];
            continue;
        end
        fprintf('正在对第 %d 个工况进行数值差分线性化...\n', i);
        
        % 提取配平点
        x_opt = results(i).x_opt;
        X_eq = x_opt(1:12);   % 12个核心状态
        U_eq = x_opt(13:16);  % 4个控制指令
        
        A = zeros(12, 12);
        B = zeros(12, 4);
        delta = 1e-5; % 数值微扰步长
        
        % 1. 计算 A 矩阵 (对 12 个状态依次进行中心差分摄动)
        for j = 1:12
            X_plus = X_eq; X_plus(j) = X_plus(j) + delta;
            X_minus = X_eq; X_minus(j) = X_minus(j) - delta;
            
            dX_plus = eval_X_dot(X_plus, U_eq, config.sim_model);
            dX_minus = eval_X_dot(X_minus, U_eq, config.sim_model);
            
            A(:, j) = (dX_plus - dX_minus) / (2 * delta);
        end
        
        % 2. 计算 B 矩阵 (对 4 个输入依次进行中心差分摄动)
        for j = 1:4
            U_plus = U_eq; U_plus(j) = U_plus(j) + delta;
            U_minus = U_eq; U_minus(j) = U_minus(j) - delta;
            
            dX_plus = eval_X_dot(X_eq, U_plus, config.sim_model);
            dX_minus = eval_X_dot(X_eq, U_minus, config.sim_model);
            
            B(:, j) = (dX_plus - dX_minus) / (2 * delta);
        end
        
        % 组装状态空间模型 (C矩阵假设全状态可观，D矩阵为0)
        C = eye(12);
        D = zeros(12, 4);
        sys_named = ss(A, B, C, D, 'StateName', desired_state_names);
        
        results(i).A = A;
        results(i).B = B;
        results(i).C = C;
        results(i).D = D;
        results(i).sys = sys_named;
        fprintf('  -> 工况 %d 线性化完成！(黑盒提取成功)\n', i);
    end
    disp('---------- 线性化任务全部完成 ----------');
end

% --- 辅助函数：运行 0 秒仿真获取状态导数 (dX) ---
function dX = eval_X_dot(X, U, sim_model_name)
    InitCond = struct('RollCmd', U(1), 'PitchCmd', U(2), 'YawCmd', U(3), 'ThrustCmd', U(4));
    
    in = Simulink.SimulationInput(sim_model_name);
    in = in.setModelParameter('StopTime', '0');
    in = in.setVariable('Initial_Condition', InitCond);
    in = in.setVariable('ModelInit_VelB',     X(1:3));
    in = in.setVariable('ModelInit_RateB',    X(4:6));
    in = in.setVariable('ModelInit_AngEuler', X(7:9));
    in = in.setVariable('ModelInit_PosE',     X(10:12));
    in = in.setVariable('TRIM_MODE', 1);
    
    try in = in.setVariable('ModelParam_envAltitude', evalin('base', 'ModelParam_envAltitude')); catch; end
    try in = in.setVariable('ModelParam_GPSLatLong', evalin('base', 'ModelParam_GPSLatLong')); catch; end
    
    simOut = sim(in);
    yout_ds = simOut.yout;
    
    % 从你模型底层的导数输出端口获取数据
    targets = {'u_b_dot', 'v_b_dot', 'w_b_dot', ...
               'p_b_dot', 'q_b_dot', 'r_b_dot', ...
               'phi_dot', 'theta_dot', 'psi_dot', ...
               'x_n_dot', 'y_n_dot', 'z_n_dot'};
               
    dX = zeros(12, 1);
    for k = 1:12
        try
            element = yout_ds.getElement(['<', targets{k}, '>']);
            if isa(element, 'Simulink.SimulationData.Signal'), dX(k) = element.Values.Data(1);
            elseif isa(element, 'timeseries'), dX(k) = element.Data(1);
            else, dX(k) = element(1); end
        catch
            element = yout_ds.getElement(targets{k});
            if isa(element, 'Simulink.SimulationData.Signal'), dX(k) = element.Values.Data(1);
            else, dX(k) = element(1); end
        end
    end
end