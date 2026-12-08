%% 几何参数
S = Geom.ReferenceArea_m2;   % m2
b = Geom.Wing.bw_m;          % m
c = Geom.Wing.MACw_m;        % m

%% 空气密度
rho = 1.225; 

%% 动导数
Aerodata.Cmq = -3.67157;
Aerodata.Clp = -0.114; %-0.00536326
Aerodata.Cnr = -0.00598581;
Aerodata.Clr = 0; %-0.148582
Aerodata.Cnp = 0; %-0.529746

%% 数据来源
file_name = 'data.xlsx';
sheet_name1 = 'V5-80_alpha-8030';
sheet_name2 = 'V5-80_beta590';

%% 数据处理
V5B0 = read_aerodata(file_name, sheet_name1, ...
    S, b, c, rho, ...
    'V_mps', 5, 'beta_deg', 0);
V20B0 = read_aerodata(file_name, sheet_name1, ...
    S, b, c, rho, ...
    'V_mps', 20, 'beta_deg', 0);
V40B0 = read_aerodata(file_name, sheet_name1, ...
    S, b, c, rho, ...
    'V_mps', 40, 'beta_deg', 0);
V60B0 = read_aerodata(file_name, sheet_name1, ...
    S, b, c, rho, ...
    'V_mps', 60, 'beta_deg', 0);
V80B0 = read_aerodata(file_name, sheet_name1, ...
    S, b, c, rho, ...
    'V_mps', 80, 'beta_deg', 0);


V5B5 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 5, 'beta_deg', 5);
V5B15 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 5, 'beta_deg', 15);
V5B30 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 5, 'beta_deg', 30);
V5B60 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 5, 'beta_deg', 60);
V5B90 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 5, 'beta_deg', 90);

V20B5 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 20, 'beta_deg', 5);
V20B15 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 20, 'beta_deg', 15);
V20B30 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 20, 'beta_deg', 30);
V20B60 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 20, 'beta_deg', 60);
V20B90 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 20, 'beta_deg', 90);


V40B5 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 40, 'beta_deg', 5);
V40B15 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 40, 'beta_deg', 15);
V40B30 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 40, 'beta_deg', 30);
V40B60 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 40, 'beta_deg', 60);
V40B90 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 40, 'beta_deg', 90);


V60B5 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 60, 'beta_deg', 5);
V60B15 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 60, 'beta_deg', 15);
V60B30 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 60, 'beta_deg', 30);
V60B60 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 60, 'beta_deg', 60);
V60B90 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 60, 'beta_deg', 90);


V80B5 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 80, 'beta_deg', 5);
V80B15 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 80, 'beta_deg', 15);
V80B30 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 80, 'beta_deg', 30);
V80B60 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 80, 'beta_deg', 60);
V80B90 = read_aerodata(file_name, sheet_name2, ...
    S, b, c, rho, ...
    'V_mps', 80, 'beta_deg', 90);


%% 数据出图
% plot_aerodata({V5B0,V20B0,V40B0,V60B0,V80B0});

% plot_aerodata({V5B5,V5B15,V5B30,V5B60,V5B90});
% plot_aerodata({V20B5,V20B15,V20B30,V20B60,V20B90});
% plot_aerodata({V40B5,V40B15,V40B30,V40B60,V40B90});
% plot_aerodata({V60B5,V60B15,V60B30,V60B60,V60B90});
% plot_aerodata({V80B5,V80B15,V80B30,V80B60,V80B90});
% 
% plot_aerodata({V5B5,V20B5,V40B5,V60B5,V80B5});
% plot_aerodata({V5B15,V20B15,V40B15,V60B15,V80B15});
% plot_aerodata({V5B30,V20B30,V40B30,V60B30,V80B30});
% plot_aerodata({V5B60,V20B60,V40B60,V60B60,V80B60});
% plot_aerodata({V5B90,V20B90,V40B90,V60B90,V80B90});

%% Aero Data Base
Aerodata.CD_base_TBL = [0.03; V20B0.CD];
Aerodata.CD_base_BP  = [-90; V20B0.alpha_deg];
Aerodata.CL_base_TBL = [0; V40B0.CL];
Aerodata.CL_base_BP = [-90; V40B0.alpha_deg];
Aerodata.Cm_base_TBL = [V5B0.Cm V20B0.Cm V40B0.Cm V60B0.Cm V80B0.Cm];
Aerodata.Cm_base_TBL = [zeros(1,5); Aerodata.Cm_base_TBL];
Aerodata.Cm_base_BP1  = [-90; V20B0.alpha_deg];
Aerodata.Cm_base_BP2  = [5 20 40 60 80];


% 定义新的 alpha 范围
alpha_new = (-90:10:30)'; 
V5B5 = interp_aero_table(V5B5, alpha_new, 'alpha_deg', struct('V_mps', 5, 'beta_deg', 5));
V5B15 = interp_aero_table(V5B15, alpha_new, 'alpha_deg', struct('V_mps', 5, 'beta_deg', 15));
V5B30 = interp_aero_table(V5B30, alpha_new, 'alpha_deg', struct('V_mps', 5, 'beta_deg', 30));
V5B60 = interp_aero_table(V5B60, alpha_new, 'alpha_deg', struct('V_mps', 5, 'beta_deg', 60));
V5B90 = interp_aero_table(V5B90, alpha_new, 'alpha_deg', struct('V_mps', 5, 'beta_deg', 90));
V20B5 = interp_aero_table(V20B5, alpha_new, 'alpha_deg', struct('V_mps', 20, 'beta_deg', 5));
V20B15 = interp_aero_table(V20B15, alpha_new, 'alpha_deg', struct('V_mps', 20, 'beta_deg', 15));
V20B30 = interp_aero_table(V20B30, alpha_new, 'alpha_deg', struct('V_mps', 20, 'beta_deg', 30));
V20B60 = interp_aero_table(V20B60, alpha_new, 'alpha_deg', struct('V_mps', 20, 'beta_deg', 60));
V20B90 = interp_aero_table(V20B90, alpha_new, 'alpha_deg', struct('V_mps', 20, 'beta_deg', 90));
V40B5 = interp_aero_table(V40B5, alpha_new, 'alpha_deg', struct('V_mps', 40, 'beta_deg', 5));
V40B15 = interp_aero_table(V40B15, alpha_new, 'alpha_deg', struct('V_mps', 40, 'beta_deg', 15));
V40B30 = interp_aero_table(V40B30, alpha_new, 'alpha_deg', struct('V_mps', 40, 'beta_deg', 30));
V40B60 = interp_aero_table(V40B60, alpha_new, 'alpha_deg', struct('V_mps', 40, 'beta_deg', 60));
V40B90 = interp_aero_table(V40B90, alpha_new, 'alpha_deg', struct('V_mps', 40, 'beta_deg', 90));
V60B5 = interp_aero_table(V60B5, alpha_new, 'alpha_deg', struct('V_mps', 60, 'beta_deg', 5));
V60B15 = interp_aero_table(V60B15, alpha_new, 'alpha_deg', struct('V_mps', 60, 'beta_deg', 15));
V60B30 = interp_aero_table(V60B30, alpha_new, 'alpha_deg', struct('V_mps', 60, 'beta_deg', 30));
V60B60 = interp_aero_table(V60B60, alpha_new, 'alpha_deg', struct('V_mps', 60, 'beta_deg', 60));
V60B90 = interp_aero_table(V60B90, alpha_new, 'alpha_deg', struct('V_mps', 60, 'beta_deg', 90));
V80B5 = interp_aero_table(V80B5, alpha_new, 'alpha_deg', struct('V_mps', 80, 'beta_deg', 5));
V80B15 = interp_aero_table(V80B15, alpha_new, 'alpha_deg', struct('V_mps', 80, 'beta_deg', 15));
V80B30 = interp_aero_table(V80B30, alpha_new, 'alpha_deg', struct('V_mps', 80, 'beta_deg', 30));
V80B60 = interp_aero_table(V80B60, alpha_new, 'alpha_deg', struct('V_mps', 80, 'beta_deg', 60));
V80B90 = interp_aero_table(V80B90, alpha_new, 'alpha_deg', struct('V_mps', 80, 'beta_deg', 90));

Aerodata.CD_delta_TBL = [Aerodata.CD_base_TBL V5B5.CD V5B15.CD V5B30.CD V5B60.CD V5B90.CD] - Aerodata.CD_base_TBL * ones(1,6);
Aerodata.CD_delta_TBL = [Aerodata.CD_delta_TBL(:,6:-1:2) Aerodata.CD_delta_TBL];
Aerodata.CD_delta_BP1 = -90:10:30;
Aerodata.CD_delta_BP2 = [-90 -60 -30 -15 -5 0 5 15 30 60 90];

Aerodata.CL_delta_TBL = [Aerodata.CL_base_TBL V5B5.CL V5B15.CL V5B30.CL V5B60.CL V5B90.CL] - Aerodata.CL_base_TBL * ones(1,6);
Aerodata.CL_delta_TBL = [Aerodata.CL_delta_TBL(:,6:-1:2) Aerodata.CL_delta_TBL];
Aerodata.CL_delta_BP1 = -90:10:30;
Aerodata.CL_delta_BP2 = [-90 -60 -30 -15 -5 0 5 15 30 60 90];

Aerodata.V5.Cm_delta_TBL = [Aerodata.Cm_base_TBL(:,1) V5B5.Cm V5B15.Cm V5B30.Cm V5B60.Cm V5B90.Cm] - Aerodata.Cm_base_TBL(:,1)*ones(1,6);
Aerodata.V5.Cm_delta_TBL = [Aerodata.V5.Cm_delta_TBL(:,6:-1:2) Aerodata.V5.Cm_delta_TBL];
Aerodata.V20.Cm_delta_TBL = [Aerodata.Cm_base_TBL(:,2) V20B5.Cm V20B15.Cm V20B30.Cm V20B60.Cm V20B90.Cm] - Aerodata.Cm_base_TBL(:,2)*ones(1,6);
Aerodata.V20.Cm_delta_TBL = [Aerodata.V20.Cm_delta_TBL(:,6:-1:2) Aerodata.V20.Cm_delta_TBL];
Aerodata.V40.Cm_delta_TBL = [Aerodata.Cm_base_TBL(:,3) V40B5.Cm V40B15.Cm V40B30.Cm V40B60.Cm V40B90.Cm] - Aerodata.Cm_base_TBL(:,3)*ones(1,6);
Aerodata.V40.Cm_delta_TBL = [Aerodata.V40.Cm_delta_TBL(:,6:-1:2) Aerodata.V40.Cm_delta_TBL];
Aerodata.V60.Cm_delta_TBL = [Aerodata.Cm_base_TBL(:,4) V60B5.Cm V60B15.Cm V60B30.Cm V60B60.Cm V60B90.Cm] - Aerodata.Cm_base_TBL(:,4)*ones(1,6);
Aerodata.V60.Cm_delta_TBL = [Aerodata.V60.Cm_delta_TBL(:,6:-1:2) Aerodata.V60.Cm_delta_TBL];
Aerodata.V80.Cm_delta_TBL = [Aerodata.Cm_base_TBL(:,5) V80B5.Cm V80B15.Cm V80B30.Cm V80B60.Cm V80B90.Cm] - Aerodata.Cm_base_TBL(:,5)*ones(1,6);
Aerodata.V80.Cm_delta_TBL = [Aerodata.V80.Cm_delta_TBL(:,6:-1:2) Aerodata.V80.Cm_delta_TBL];
Aerodata.Cm_delta_TBL(:,:,1) = Aerodata.V5.Cm_delta_TBL;
Aerodata.Cm_delta_TBL(:,:,2) = Aerodata.V20.Cm_delta_TBL;
Aerodata.Cm_delta_TBL(:,:,3) = Aerodata.V40.Cm_delta_TBL;
Aerodata.Cm_delta_TBL(:,:,4) = Aerodata.V60.Cm_delta_TBL;
Aerodata.Cm_delta_TBL(:,:,5) = Aerodata.V80.Cm_delta_TBL;
Aerodata.Cm_delta_BP1 = -90:10:30;
Aerodata.Cm_delta_BP2 = [-90 -60 -30 -15 -5 0 5 15 30 60 90];
Aerodata.Cm_delta_BP3 = [5 20 40 60 80];

Aerodata.CY_base_TBL = zeros(13,5);
Aerodata.V5.CY_delta_TBL = [Aerodata.CY_base_TBL(:,1) V5B5.CY V5B15.CY V5B30.CY V5B60.CY V5B90.CY] - Aerodata.CY_base_TBL(:,1)*ones(1,6);
Aerodata.V5.CY_delta_TBL = [-Aerodata.V5.CY_delta_TBL(:,6:-1:2) Aerodata.V5.CY_delta_TBL];
Aerodata.V20.CY_delta_TBL = [Aerodata.CY_base_TBL(:,2) V20B5.CY V20B15.CY V20B30.CY V20B60.CY V20B90.CY] - Aerodata.CY_base_TBL(:,2)*ones(1,6);
Aerodata.V20.CY_delta_TBL = [-Aerodata.V20.CY_delta_TBL(:,6:-1:2) Aerodata.V20.CY_delta_TBL];
Aerodata.V40.CY_delta_TBL = [Aerodata.CY_base_TBL(:,3) V40B5.CY V40B15.CY V40B30.CY V40B60.CY V40B90.CY] - Aerodata.CY_base_TBL(:,3)*ones(1,6);
Aerodata.V40.CY_delta_TBL = [-Aerodata.V40.CY_delta_TBL(:,6:-1:2) Aerodata.V40.CY_delta_TBL];
Aerodata.V60.CY_delta_TBL = [Aerodata.CY_base_TBL(:,4) V60B5.CY V60B15.CY V60B30.CY V60B60.CY V60B90.CY] - Aerodata.CY_base_TBL(:,4)*ones(1,6);
Aerodata.V60.CY_delta_TBL = [-Aerodata.V60.CY_delta_TBL(:,6:-1:2) Aerodata.V60.CY_delta_TBL];
Aerodata.V80.CY_delta_TBL = [Aerodata.CY_base_TBL(:,5) V80B5.CY V80B15.CY V80B30.CY V80B60.CY V80B90.CY] - Aerodata.CY_base_TBL(:,5)*ones(1,6);
Aerodata.V80.CY_delta_TBL = [-Aerodata.V80.CY_delta_TBL(:,6:-1:2) Aerodata.V80.CY_delta_TBL];
Aerodata.CY_delta_TBL(:,:,1) = Aerodata.V5.CY_delta_TBL;
Aerodata.CY_delta_TBL(:,:,2) = Aerodata.V20.CY_delta_TBL;
Aerodata.CY_delta_TBL(:,:,3) = Aerodata.V40.CY_delta_TBL;
Aerodata.CY_delta_TBL(:,:,4) = Aerodata.V60.CY_delta_TBL;
Aerodata.CY_delta_TBL(:,:,5) = Aerodata.V80.CY_delta_TBL;
Aerodata.CY_delta_BP1 = -90:10:30;
Aerodata.CY_delta_BP2 = [-90 -60 -30 -15 -5 0 5 15 30 60 90];
Aerodata.CY_delta_BP3 = [5 20 40 60 80];

Aerodata.Cl_base_TBL = zeros(13,5);
Aerodata.V5.Cl_delta_TBL = [Aerodata.Cl_base_TBL(:,1) V5B5.Cl V5B15.Cl V5B30.Cl V5B60.Cl V5B90.Cl] - Aerodata.Cl_base_TBL(:,1)*ones(1,6);
Aerodata.V5.Cl_delta_TBL = [-Aerodata.V5.Cl_delta_TBL(:,6:-1:2) Aerodata.V5.Cl_delta_TBL];
Aerodata.V20.Cl_delta_TBL = [Aerodata.Cl_base_TBL(:,2) V20B5.Cl V20B15.Cl V20B30.Cl V20B60.Cl V20B90.Cl] - Aerodata.Cl_base_TBL(:,2)*ones(1,6);
Aerodata.V20.Cl_delta_TBL = [-Aerodata.V20.Cl_delta_TBL(:,6:-1:2) Aerodata.V20.Cl_delta_TBL];
Aerodata.V40.Cl_delta_TBL = [Aerodata.Cl_base_TBL(:,3) V40B5.Cl V40B15.Cl V40B30.Cl V40B60.Cl V40B90.Cl] - Aerodata.Cl_base_TBL(:,3)*ones(1,6);
Aerodata.V40.Cl_delta_TBL = [-Aerodata.V40.Cl_delta_TBL(:,6:-1:2) Aerodata.V40.Cl_delta_TBL];
Aerodata.V60.Cl_delta_TBL = [Aerodata.Cl_base_TBL(:,4) V60B5.Cl V60B15.Cl V60B30.Cl V60B60.Cl V60B90.Cl] - Aerodata.Cl_base_TBL(:,4)*ones(1,6);
Aerodata.V60.Cl_delta_TBL = [-Aerodata.V60.Cl_delta_TBL(:,6:-1:2) Aerodata.V60.Cl_delta_TBL];
Aerodata.V80.Cl_delta_TBL = [Aerodata.Cl_base_TBL(:,5) V80B5.Cl V80B15.Cl V80B30.Cl V80B60.Cl V80B90.Cl] - Aerodata.Cl_base_TBL(:,5)*ones(1,6);
Aerodata.V80.Cl_delta_TBL = [-Aerodata.V80.Cl_delta_TBL(:,6:-1:2) Aerodata.V80.Cl_delta_TBL];
Aerodata.Cl_delta_TBL(:,:,1) = Aerodata.V5.Cl_delta_TBL;
Aerodata.Cl_delta_TBL(:,:,2) = Aerodata.V20.Cl_delta_TBL;
Aerodata.Cl_delta_TBL(:,:,3) = Aerodata.V40.Cl_delta_TBL;
Aerodata.Cl_delta_TBL(:,:,4) = Aerodata.V60.Cl_delta_TBL;
Aerodata.Cl_delta_TBL(:,:,5) = Aerodata.V80.Cl_delta_TBL;
Aerodata.Cl_delta_BP1 = -90:10:30;
Aerodata.Cl_delta_BP2 = [-90 -60 -30 -15 -5 0 5 15 30 60 90];
Aerodata.Cl_delta_BP3 = [5 20 40 60 80];

Aerodata.Cn_base_TBL = zeros(13,5);
Aerodata.V5.Cn_delta_TBL = [Aerodata.Cn_base_TBL(:,1) V5B5.Cn V5B15.Cn V5B30.Cn V5B60.Cn V5B90.Cn] - Aerodata.Cn_base_TBL(:,1)*ones(1,6);
Aerodata.V5.Cn_delta_TBL = [-Aerodata.V5.Cn_delta_TBL(:,6:-1:2) Aerodata.V5.Cn_delta_TBL];
Aerodata.V20.Cn_delta_TBL = [Aerodata.Cn_base_TBL(:,2) V20B5.Cn V20B15.Cn V20B30.Cn V20B60.Cn V20B90.Cn] - Aerodata.Cn_base_TBL(:,2)*ones(1,6);
Aerodata.V20.Cn_delta_TBL = [-Aerodata.V20.Cn_delta_TBL(:,6:-1:2) Aerodata.V20.Cn_delta_TBL];
Aerodata.V40.Cn_delta_TBL = [Aerodata.Cn_base_TBL(:,3) V40B5.Cn V40B15.Cn V40B30.Cn V40B60.Cn V40B90.Cn] - Aerodata.Cn_base_TBL(:,3)*ones(1,6);
Aerodata.V40.Cn_delta_TBL = [-Aerodata.V40.Cn_delta_TBL(:,6:-1:2) Aerodata.V40.Cn_delta_TBL];
Aerodata.V60.Cn_delta_TBL = [Aerodata.Cn_base_TBL(:,4) V60B5.Cn V60B15.Cn V60B30.Cn V60B60.Cn V60B90.Cn] - Aerodata.Cn_base_TBL(:,4)*ones(1,6);
Aerodata.V60.Cn_delta_TBL = [-Aerodata.V60.Cn_delta_TBL(:,6:-1:2) Aerodata.V60.Cn_delta_TBL];
Aerodata.V80.Cn_delta_TBL = [Aerodata.Cn_base_TBL(:,5) V80B5.Cn V80B15.Cn V80B30.Cn V80B60.Cn V80B90.Cn] - Aerodata.Cn_base_TBL(:,5)*ones(1,6);
Aerodata.V80.Cn_delta_TBL = [-Aerodata.V80.Cn_delta_TBL(:,6:-1:2) Aerodata.V80.Cn_delta_TBL];
Aerodata.Cn_delta_TBL(:,:,1) = Aerodata.V5.Cn_delta_TBL;
Aerodata.Cn_delta_TBL(:,:,2) = Aerodata.V20.Cn_delta_TBL;
Aerodata.Cn_delta_TBL(:,:,3) = Aerodata.V40.Cn_delta_TBL;
Aerodata.Cn_delta_TBL(:,:,4) = Aerodata.V60.Cn_delta_TBL;
Aerodata.Cn_delta_TBL(:,:,5) = Aerodata.V80.Cn_delta_TBL;
Aerodata.Cn_delta_BP1 = -90:10:30;
Aerodata.Cn_delta_BP2 = [-90 -60 -30 -15 -5 0 5 15 30 60 90];
Aerodata.Cn_delta_BP3 = [5 20 40 60 80];



