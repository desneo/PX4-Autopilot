%% 1. 飞机几何与惯量参数
Geom.Mass_kg = 5; % kg   

% 转动惯量 (kg·m²) 
Geom.Jxx_kgm2 = 139854.443 *10^(-6);  % kgm2
Geom.Jxy_kgm2 = 0.722*10^(-6);    % kgm2
Geom.Jxz_kgm2 = -13.832*10^(-6);     % kgm2      
Geom.Jyy_kgm2 = 139243.196*10^(-6);  % kgm2    
Geom.Jyz_kgm2 = 2.854*10^(-6);     % kgm2    
Geom.Jzz_kgm2 = 190491.783*10^(-6);     % kgm2    

Geom.J_kgm2 = [Geom.Jxx_kgm2 Geom.Jxy_kgm2 Geom.Jxz_kgm2;
              Geom.Jxy_kgm2 Geom.Jyy_kgm2 Geom.Jyz_kgm2;
              Geom.Jxz_kgm2 Geom.Jyz_kgm2 Geom.Jzz_kgm2];
              
% 翼展、面积、弦长 
Geom.ReferenceArea_m2 = 0.092;      % m2
Geom.Wing.bw_m = 488.39*10^(-3);    % m
Geom.Wing.MACw_m = 86.75*10^(-3);   % m;  

Geom.Xcg = -0.240*10^(-3);    % m
Geom.Ycg = 42.840*10^(-3);    % m
Geom.Zcg = 0.390 *10^(-3);    % m

%% 旋翼几何参数
Geom.Prop.D = 13*0.0254;          % m (1313桨，匹配5315KV380_1313电机)
Geom.Prop1.Xac = -295*10^(-3);    % m
Geom.Prop1.Yac = -48.11*10^(-3);  % m
Geom.Prop1.Zac = 0;               % m
Geom.Prop1.installangle = [180 0 0]; %deg
Geom.Prop2.Xac = 0;               % m
Geom.Prop2.Yac = -48.11*10^(-3);  % m
Geom.Prop2.Zac = 295*10^(-3);     % m
Geom.Prop2.installangle = [180 0 0]; %deg
Geom.Prop3.Xac = 295*10^(-3);     % m
Geom.Prop3.Yac = -48.11*10^(-3);  % m
Geom.Prop3.Zac = 0;               % m
Geom.Prop3.installangle = [180 0 0]; %deg
Geom.Prop4.Xac = 0;               % m
Geom.Prop4.Yac = -48.11*10^(-3);  % m
Geom.Prop4.Zac = -295*10^(-3);    % m
Geom.Prop4.installangle = [180 0 0]; %deg

%% 旋转矩阵 体轴-> 结构坐标系
DCM_b2struc;
Geom.Prop1.cg2ac = DCM_b2s'*[Geom.Prop1.Xac-Geom.Xcg;Geom.Prop1.Yac-Geom.Ycg;Geom.Prop1.Zac-Geom.Zcg];
Geom.Prop2.cg2ac = DCM_b2s'*[Geom.Prop2.Xac-Geom.Xcg;Geom.Prop2.Yac-Geom.Ycg;Geom.Prop2.Zac-Geom.Zcg];
Geom.Prop3.cg2ac = DCM_b2s'*[Geom.Prop3.Xac-Geom.Xcg;Geom.Prop3.Yac-Geom.Ycg;Geom.Prop3.Zac-Geom.Zcg];
Geom.Prop4.cg2ac = DCM_b2s'*[Geom.Prop4.Xac-Geom.Xcg;Geom.Prop4.Yac-Geom.Ycg;Geom.Prop4.Zac-Geom.Zcg];


