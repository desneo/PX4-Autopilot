% 初始状态 (Initial Conditions)
Initial_Condition.u0_b_mps = 0;            
Initial_Condition.v0_b_mps = 0;
Initial_Condition.w0_b_mps = 0;
Initial_Condition.p0_b_rps = 0;
Initial_Condition.q0_b_rps = 0;
Initial_Condition.r0_b_rps = 0;
Initial_Condition.phi0_deg = 0;
Initial_Condition.theta0_deg = 0;           
Initial_Condition.psi0_deg = 0;
Initial_Condition.x0_n_m = 0;
Initial_Condition.y0_n_m = 0;
Initial_Condition.z0_n_m = 0;          

% 控制指令初始猜测值 (配平起点)
Initial_Condition.RollCmd   = 0;  % 范围 [-1, 1]
Initial_Condition.PitchCmd  = 0;  % 范围 [-1, 1]
Initial_Condition.YawCmd    = 0;  % 范围 [-1, 1]
Initial_Condition.ThrustCmd = 1; % 范围 [0, 1] (给个30%油门作为初值，不要从0起步，利于优化器收敛)