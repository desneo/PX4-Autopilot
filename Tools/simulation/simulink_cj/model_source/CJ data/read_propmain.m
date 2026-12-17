%% 读取 1313N Scaled 数据（APC PER3_13x13N 按 KV380_1313 台架静点缩放）
prop_data = readtable('Scaled_1313NPropeller_Data.csv');

sorted_data = sortrows(prop_data, 'J_Adv_Ratio_');

table_1d = groupsummary(sorted_data, 'J_Adv_Ratio_', 'mean', {'Ct', 'Cq', 'Cp'});
table_1d.Properties.VariableNames{'mean_Ct'} = 'Ct';
table_1d.Properties.VariableNames{'mean_Cq'} = 'Cq';
table_1d.Properties.VariableNames{'mean_Cp'} = 'Cp';

% 1. 提取带噪声的 J, Ct, Cq, Cp
J_raw  = table_1d.J_Adv_Ratio_;
Ct_raw = table_1d.Ct;
Cq_raw = table_1d.Cq;
Cp_raw = table_1d.Cp;

% 2. 使用二次或三次多项式进行曲线拟合 (Polyfit)，彻底滤除高频局部震荡
% 1313N 高螺距桨使用 4 阶多项式可保证 Ct(J) 严格单调且 J=0 贴合台架静推力
poly_order = 4; 

p_Ct = polyfit(J_raw, Ct_raw, poly_order);
p_Cq = polyfit(J_raw, Cq_raw, poly_order);
p_Cp = polyfit(J_raw, Cp_raw, poly_order);

% 3. 生成全新、绝对等间距、绝对单调递增的 Simulink 查表 X 轴断点
% 例如生成 50 个点，这样查表效率最高，且绝对不会引起插值尖刺
Propdata.J_BP = linspace(min(J_raw), max(J_raw), 50)';

% 4. 计算拟合后的平滑 Y 轴数据
Propdata.Ct_TBL = polyval(p_Ct, Propdata.J_BP);
Propdata.Cq_TBL = polyval(p_Cq, Propdata.J_BP);
Propdata.Cp_TBL = polyval(p_Cp, Propdata.J_BP);


%% 几何参数
% D = Geom.Prop.D;   % m

%% 空气密度
% rho = 1.225; 

%% 数据来源
% file_name = 'data.xlsx';
% sheet_name1 = '15x10动力数据_-5~65米每秒';
% sheet_name2 = '15x12动力数据_-5~85米每秒';

%% 1510读取数据
% V0 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 0);
% 
% V5 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 5);
% 
% V10 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 10);
% 
% V15 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 15);
% 
% V20 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 20);
% V20 = V20(2:19,:);
% 
% V25 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 25);
% V25 = V25(3:19,:);
% 
% V30 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 30);
% V30 = V30(5:19,:);
% 
% V35 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 35);
% V35 = V35(7:19,:);
% 
% V40 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 40);
% V40 = V40(9:19,:);
% 
% V45 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 45);
% V45 = V45(11:19,:);
% 
% V50 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 50);
% V50 = V50(13:19,:);
% 
% V55 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 55);
% V55 = V55(15:19,:);
% 
% V60 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 60);
% V60 = V60(17:19,:);
% 
% V65 = read_propdata(file_name, sheet_name1, ...
%     D, rho, ...
%     'V(m/s)', 65);
% V65 = V65(19,:);

%% 1512读取数据
% V0 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 0);
% 
% V5 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 5);
% 
% V10 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 10);
% 
% V15 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 15);
% V15 = V15(3:end,:);
% 
% V20 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 20);
% V20 = V20(5:end,:);
% 
% V25 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 25);
% V25 = V25(6:end,:);
% 
% V30 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 30);
% V30 = V30(8:end,:);
% 
% V35 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 35);
% V35 = V35(9:end,:);
% 
% V40 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 40);
% V40 = V40(11:end,:);
% 
% V45 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 45);
% V45 = V45(13:end,:);
% 
% V50 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 50);
% V50 = V50(14:end,:);
% 
% V55 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 55);
% V55 = V55(16:end,:);
% 
% V60 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 60);
% V60 = V60(17:end,:);
% 
% V65 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 65);
% V65 = V65(19:end,:);
% 
% V70 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 70);
% V70 = V70(21:end,:);
% 
% V75 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 75);
% V75 = V75(22:end,:);
% 
% V80 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 80);
% V80 = V80(24:end,:);
% 
% V85 = read_propdata(file_name, sheet_name2, ...
%     D, rho, ...
%     'V(m/s)', 85);
% V85 = V85(26:end,:);

%% 数据出图
% 1510
% tables_cell = {V0,V5,V10,V15,V20,V25,V30,V35,V40,V45,V50,V55,V60,V65};
% plot_propdata(tables_cell,'RPM');
% plot_propdata(tables_cell,'J');

% 1512
% tables_cell = {V0,V5,V10,V15,V20,V25,V30,V35,V40,V45,V50,V55,V60,V65,V70,V75,V80,V85};
% plot_propdata(tables_cell,'RPM');
% plot_propdata(tables_cell,'J');

%% Table
% 1510 Prop Data 
% Propdata.J_BP = [flip(V5.J); flip(V15.J(1:16)); flip(V45.J(1:6))]; % J  d41
% Propdata.Ct_TBL = [flip(V5.Ct); flip(V15.Ct(1:16)); flip(V45.Ct(1:6))]; % d41
% Propdata.Cm_TBL = [flip(V5.Cm); flip(V15.Cm(1:16)); flip(V45.Cm(1:6))]; % d41
% Propdata.Cp_TBL = [flip(V5.Cp); flip(V15.Cp(1:16)); flip(V45.Cp(1:6))]; % d41

% 1512 Prop Data 
% V_all = [V0.("V(m/s)");V5.("V(m/s)");V10.("V(m/s)");V15.("V(m/s)");
%         V20.("V(m/s)");V25.("V(m/s)");V30.("V(m/s)");V35.("V(m/s)");
%         V40.("V(m/s)");V45.("V(m/s)");V50.("V(m/s)");V55.("V(m/s)");
%         V60.("V(m/s)");V65.("V(m/s)");V70.("V(m/s)");V75.("V(m/s)");
%         V80.("V(m/s)");V85.("V(m/s)")];
% RPM_all = [V0.RPM;V5.RPM;V10.RPM;V15.RPM;
%         V20.RPM;V25.RPM;V30.RPM;V35.RPM;
%         V40.RPM;V45.RPM;V50.RPM;V55.RPM;
%         V60.RPM;V65.RPM;V70.RPM;V75.RPM;
%         V80.RPM;V85.RPM];
% Ct_all = [V0.Ct;V5.Ct;V10.Ct;V15.Ct;
%         V20.Ct;V25.Ct;V30.Ct;V35.Ct;
%         V40.Ct;V45.Ct;V50.Ct;V55.Ct;
%         V60.Ct;V65.Ct;V70.Ct;V75.Ct;
%         V80.Ct;V85.Ct];
% Cm_all = [V0.Cm;V5.Cm;V10.Cm;V15.Cm;
%         V20.Cm;V25.Cm;V30.Cm;V35.Cm;
%         V40.Cm;V45.Cm;V50.Cm;V55.Cm;
%         V60.Cm;V65.Cm;V70.Cm;V75.Cm;
%         V80.Cm;V85.Cm];
% Cp_all = [V0.Cp;V5.Cp;V10.Cp;V15.Cp;
%         V20.Cp;V25.Cp;V30.Cp;V35.Cp;
%         V40.Cp;V45.Cp;V50.Cp;V55.Cp;
%         V60.Cp;V65.Cp;V70.Cp;V75.Cp;
%         V80.Cp;V85.Cp];

% 1. 构建散点插值器
% 注意：插值方法推荐用 'linear' 或 'natural'，外推方法推荐用 'linear' 以保持梯度连续
% Ft = scatteredInterpolant(V_all, RPM_all, Ct_all, 'natural', 'linear');
% Fm = scatteredInterpolant(V_all, RPM_all, Cm_all, 'natural', 'linear');
% Fp = scatteredInterpolant(V_all, RPM_all, Cp_all, 'natural', 'linear');
% 2. 定义 Simulink 2D 查表所需的标准正交节点向量 (Breakpoints)
% Propdata.V_BP = 0:5:85;                           % 速度向量
% Propdata.RPM_BP = min(RPM_all):500:max(RPM_all);  % 转速向量
% 3. 生成完整的二维网格
% [V_grid, RPM_grid] = meshgrid(Propdata.V_BP, Propdata.RPM_BP);
% 4. 计算网格上每一个点的值，填满整个矩阵
% Propdata.Ct_TBL = Ft(V_grid, RPM_grid);
% Propdata.Cm_TBL = Fm(V_grid, RPM_grid);
% Propdata.Cp_TBL = Fp(V_grid, RPM_grid);
% 5. 抹平负拉力深渊：将表格中所有小于 0 的数值强制替换为 0.001
% Propdata.Ct_TBL(Propdata.Ct_TBL < 0) = 0.001;
% Propdata.Cm_TBL(Propdata.Cm_TBL < 0) = 0.001;
% Propdata.Cp_TBL(Propdata.Cp_TBL < 0) = 0.001;
