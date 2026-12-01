function verify_design_sensitivity(route,event,output)
% Check whether the shorter final drive is robust to a speed-policy change.
output=fsd.outputFolder(output);
cfg=fs_config("Detailed","Acceleration");
candidates=table(cfg.p.chainRatio*[1;1.1],'VariableNames',{'chainRatio'});
routeData=readtable(route);
tableBySpeed=cell(2,1);
scales=[0.9;1.1];
for i=1:numel(scales)
    adjusted=routeData;
    adjusted.target_speed_mps=scales(i)*routeData.target_speed_mps;
    speedRoute=fullfile(output,"route-"+i+".csv");
    writetable(adjusted,speedRoute);
    study=fs_course_study(speedRoute,event,candidates,fullfile(output,"speed-"+i),Profile="Detailed");
    tableBySpeed{i}=addvars(study,repmat(scales(i),height(study),1), ...
        'Before','Case','NewVariableNames','ReferenceSpeedScale');
end
comparison=vertcat(tableBySpeed{:});
assert(height(comparison)==4 && all(comparison.Status=="COMPLETE"), ...
    'The speed-reference check must complete both designs at both speeds.');
writetable(comparison,fullfile(output,'design-sensitivity.csv'));

time75m=zeros(height(candidates),1);
terminalSpeed=time75m;
energy=time75m;
for i=1:height(candidates)
    [r,c]=fs_lite_run("Detailed","Acceleration",struct('Parameters',table2struct(candidates(i,:))));
    trace=fullfile(output,"acceleration-"+i+"-trace.csv");
    fs_event_trace(r,trace,c);
    timing=fullfile(cfg.root,'config','events','acceleration.json');
    score=fsd.scoreTrace(trace,timing,fullfile(output,"acceleration-"+i+"-score.json"));
    m=fs_metrics(r,c);
    assert(string(score.status)=="COMPLETE" && abs(score.time_75m_s-m.Acceleration75m_s)<1e-9, ...
        'The independent 75 m crossing must agree with the logged vehicle metric.');
    time75m(i)=score.time_75m_s;
    terminalSpeed(i)=score.terminal_speed_mps;
    energy(i)=score.net_pack_energy_j/1000;
end
acceleration=addvars(candidates,time75m,terminalSpeed,energy, ...
    'NewVariableNames',{'Time75m_s','TerminalSpeed_mps','NetPackEnergy_kJ'});
writetable(acceleration,fullfile(output,'design-acceleration.csv'));
end
