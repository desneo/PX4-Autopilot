function CJ_CheckNavigationInitialization(outputFile)
%CJ_CHECKNAVIGATIONINITIALIZATION 验证非单位姿态 NavInit 的方向与初值语义。

projectRoot=fileparts(mfilename('fullpath'));
if nargin<1 || isempty(outputFile)
    outputFile=fullfile(projectRoot,'reference','nav_initialization_check.csv');
end
addpath(projectRoot,fullfile(projectRoot,'library'));
initFile=strrep(fullfile(projectRoot,'Init_CJ.m'),'''','''''');
evalin('base',sprintf('run(''%s'');',initFile));
CJ_DefineBusTypes(projectRoot);
mdl='CJ_Gazebo_Plant';
load_system(fullfile(projectRoot,[mdl '.slx']));
set_param(mdl,'SimulationCommand','update');
template=createInputDataset(mdl,'UpdateDiagram',false);

cases(1).name='yaw90deg';
cases(1).q=[cos(pi/4) 0 0 sin(pi/4)];
cases(2).name='rpy_nonzero';
cases(2).q=reshape(CJ_EulerToQuaternionNB([0.2 -0.15 0.7]),1,[]);
position=[12 -4 -30];
velocity=[3 -1 0.5];
rates=[0.1 -0.2 0.3];
origin=[39 115 100];

for caseIndex=1:numel(cases)
    ds=template;
    for k=1:4, ds{k}=timeseries(0,0); end
    env=ds{5};
    env.gravity_ned_mps2=timeseries([0 0 9.80665],0);
    env.wind_ned_mps=timeseries([0 0 0],0);
    env.temperature_K=timeseries(288.15,0);
    env.pressure_Pa=timeseries(101325,0);
    env.density_kgpm3=timeseries(1.225,0);
    env.speed_of_sound_mps=timeseries(340.294,0);
    env.terrain15_m=timeseries(zeros(1,15),0);
    ds{5}=env;
    nav=ds{6};
    nav.position_ned_m=timeseries(position,0);
    nav.velocity_body_mps=timeseries(velocity,0);
    nav.attitude_q_nb=timeseries(cases(caseIndex).q,0);
    nav.body_rates_rps=timeseries(rates,0);
    nav.origin_lla=timeseries(origin,0);
    ds{6}=nav;

    simIn=Simulink.SimulationInput(mdl);
    simIn=simIn.setExternalInput(ds);
    simIn=simIn.setModelParameter('StopTime','0','SaveOutput','on', ...
        'OutputSaveName','yout','SaveFormat','Dataset','SaveTime','on', ...
        'TimeSaveName','tout','SignalLogging','off');
    simOut=sim(simIn);
    stateElement=simOut.yout{1};
    if isa(stateElement,'Simulink.SimulationData.Signal')
        state=stateElement.Values;
    else
        state=stateElement;
    end
    qOut=reshape(squeeze(state.q.Data),1,[]);
    dcmOut=squeeze(state.DCM_n2b.Data);
    expectedDcm=quaternionToRotationNB(cases(caseIndex).q)';
    qError=max(abs(qOut-cases(caseIndex).q));
    dcmError=max(abs(dcmOut-expectedDcm),[],'all');
    positionOut=[state.x_n_m.Data state.y_n_m.Data state.z_n_m.Data];
    velocityOut=[state.u_b_mps.Data state.v_b_mps.Data state.w_b_mps.Data];
    ratesOut=[state.p_b_rps.Data state.q_b_rps.Data state.r_b_rps.Data];
    positionError=max(abs(positionOut-position));
    velocityError=max(abs(velocityOut-velocity));
    ratesError=max(abs(ratesOut-rates));
    assert(qError<1e-12 && dcmError<1e-12 && positionError<1e-12 && ...
        velocityError<1e-12 && ratesError<1e-12, ...
        'NavInit 非零初值验证失败：%s',cases(caseIndex).name);

    result(caseIndex).case_name=cases(caseIndex).name; %#ok<AGROW>
    for k=1:4
        result(caseIndex).(sprintf('q_input_%d',k))=cases(caseIndex).q(k);
        result(caseIndex).(sprintf('q_output_%d',k))=qOut(k);
    end
    result(caseIndex).q_max_abs_error=qError;
    result(caseIndex).dcm_max_abs_error=dcmError;
    result(caseIndex).position_max_abs_error=positionError;
    result(caseIndex).velocity_max_abs_error=velocityError;
    result(caseIndex).rates_max_abs_error=ratesError;
end

writetable(struct2table(result),outputFile);
fprintf('NavInit orientation/initial-state checks passed: %s\n',outputFile);
end

function R=quaternionToRotationNB(q)
q=q/norm(q);
w=q(1); x=q(2); y=q(3); z=q(4);
R=[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y); ...
   2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x); ...
   2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)];
end
