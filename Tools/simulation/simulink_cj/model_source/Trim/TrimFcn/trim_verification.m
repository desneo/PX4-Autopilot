function trim_verification(config, results, case_idx)
% TRIM_VERIFICATION 多工况仿真验证与多变量出图（5秒动态仿真版 - 纯独立变量架构）
%   调用示例: 
%       trim_verification(config, results, 1)
    if nargin < 3
        case_idx = 1; 
    end
    
    disp(['---------- 开始执行 [工况 ', num2str(case_idx), '] 的 5s 动态仿真验证与出图 ----------']);
    
    if length(results) < case_idx || ~results(case_idx).success
        disp(['-> 错误: 指定的工况 ', num2str(case_idx), ' 不存在或 success 标志为 0。']);
        return;
    end
    
    % 从配平结果中提取最优解向量 (16维)
    x_opt = results(case_idx).x_opt;
    
    % 1. 配置控制指令 (模型中唯一保留在 Initial_Condition 结构体中的元素)
    try
        InitCond = evalin('base', 'Initial_Condition');
    catch
        InitCond = struct();
    end
    InitCond.RollCmd   = x_opt(13);
    InitCond.PitchCmd  = x_opt(14);
    InitCond.YawCmd    = x_opt(15);
    InitCond.ThrustCmd = x_opt(16);
    
    % 2. 构造独立的全局状态变量 (严格按照 6DOF 模块封装的行列向量格式)
    ModelInit_VelB     = [x_opt(1); x_opt(2); x_opt(3)];       % 3x1 列向量
    ModelInit_RateB    = [x_opt(4); x_opt(5); x_opt(6)];       % 3x1 列向量
    ModelInit_AngEuler = [x_opt(7), x_opt(8), x_opt(9)];       % 1x3 行向量 (单位: 弧度)
    ModelInit_PosE     = [x_opt(10), x_opt(11), x_opt(12)];    % 1x3 行向量 (Z为负高度)
    
    % 3. 继承地球环境参数
    try
        ModelParam_envAltitude = evalin('base', 'ModelParam_envAltitude');
        ModelParam_GPSLatLong  = evalin('base', 'ModelParam_GPSLatLong');
    catch
        ModelParam_envAltitude = -50; 
        ModelParam_GPSLatLong  = [40.1540302, 116.2593683];
    end

    % 诊断打印
    V_T_val = norm(ModelInit_VelB);
    fprintf('-> 诊断：初始状态已加载。V_T = %.2f m/s, pitch0 = %.2f deg, 高度 = %.2f m\n', ...
            V_T_val, ModelInit_AngEuler(2) * 180 / pi, -ModelInit_PosE(3));
          
    disp('-> 开始执行 5.0 秒全动态 Simulink 仿真...');
    
    % 4. 配置 5 秒仿真并运行
    simIn = Simulink.SimulationInput(config.sim_model);
    simIn = simIn.setModelParameter('StopTime', '5.0');
    
    % 批量无死角注入所有变量
    simIn = simIn.setVariable('Initial_Condition', InitCond); 
    simIn = simIn.setVariable('ModelInit_VelB', ModelInit_VelB);
    simIn = simIn.setVariable('ModelInit_RateB', ModelInit_RateB);
    simIn = simIn.setVariable('ModelInit_AngEuler', ModelInit_AngEuler);
    simIn = simIn.setVariable('ModelInit_PosE', ModelInit_PosE);
    simIn = simIn.setVariable('ModelParam_envAltitude', ModelParam_envAltitude);
    simIn = simIn.setVariable('ModelParam_GPSLatLong', ModelParam_GPSLatLong);
    
    % 【关键】：强制开启开环配平模式 (旁路 PID 和 可能存在的限幅死区)
    simIn = simIn.setVariable('TRIM_MODE', 1); 
    
    simOut = sim(simIn);
    
    if isa(simOut, 'Simulink.SimulationOutput') && (isprop(simOut, 'yout') || ismember('yout', simOut.who))
        yout_data = simOut.yout;
    else
        yout_data = evalin('base', 'yout');
    end
    
    % 5. 绘图逻辑 (包含 RPM 四电机端口)
    var_list = {'<alpha_deg>', '<beta_deg>', '<Mach>', '<h_m>',... 
                '<phi_deg>', '<theta_deg>', '<psi_deg>', ...
                '<u_b_mps>', '<v_b_mps>', '<w_b_mps>', ...
                '<p_b_rps>', '<q_b_rps>', '<r_b_rps>',...
                '<RPM1>', '<RPM2>', '<RPM3>', '<RPM4>', '<thrust_N>'};
    num_vars = length(var_list);
    
    figure('Name', ['Flight States Verification - Case ', num2str(case_idx)], ...
           'Color', 'w', 'Position', [100 + (case_idx-1)*60, 100, 1400, 900]);
           
    for i = 1:num_vars
        subplot(6, 3, i);
        sigName = var_list{i};
        
        try
            sig = yout_data.getElement(sigName);
            if isa(sig, 'Simulink.SimulationData.Dataset')
                sig = sig.getElement(1); 
            end
            
            if isa(sig, 'Simulink.SimulationData.Signal')
                t_data = sig.Values.Time;
                y_data = squeeze(sig.Values.Data); 
            elseif isa(sig, 'timeseries')
                t_data = sig.Time;
                y_data = squeeze(sig.Data);
            else
                error('不可识别的数据格式');
            end
            
            plot(t_data, y_data, 'LineWidth', 1.5);
            grid on; xlabel('Time (s)', 'FontSize', 8);
            
            clean_title = regexprep(sigName, '[<>]', '');
            title(clean_title, 'Interpreter', 'none', 'FontSize', 10);
            
        catch ME
            error_msg = {'Plot Failed:', sigName};
            text(0.5, 0.5, error_msg, 'HorizontalAlignment', 'center', 'Color', 'r', 'FontSize', 8, 'Interpreter', 'none');
            axis off;
        end
    end
    
    sgtitle(sprintf('Flight Control System - Case %d Verification', case_idx), 'FontSize', 14, 'FontWeight', 'bold');
    disp(['--- 工况 ', num2str(case_idx), ' 5s 动态验证执行完毕 ---']);
end