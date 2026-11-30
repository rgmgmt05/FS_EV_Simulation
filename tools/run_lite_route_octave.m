function run_lite_route_octave(routeFile,traceFile,course,chainScale)
% Produce actual vehicle histories for independent gate scoring on CI.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);
c=lite_octave_config(root,'Baseline',0);
c.profile='Baseline'; c.scenario=course;
assert(isscalar(chainScale) && isfinite(chainScale) && chainScale>0);
c.p.chainRatio=c.p.chainRatio*chainScale;
c.scenarioID=1;
route=dlmread(routeFile,',',1,0);
c.duration=ceil(1.25*route(end,1)/mean(route(:,4))+8);
r=fsd.liteRun(c,struct('Route',route,'SampleEvery',round(.05/c.step)));
r.options=struct('Route',route,'RouteName',course,'Duration',c.duration, ...
    'Parameters',struct('chainRatio',c.p.chainRatio));
r.source=struct('revision',getenv('GITHUB_SHA'),'courseFile',routeFile, ...
    'setup','provisional','chainRatio',c.p.chainRatio);
if strcmp(course,'ASE')
    r.source.routeSource='JSAE FSAEJ-simulator v2.1.0 ASE_Endurance.zip';
    r.source.routeLicense='CC BY-NC-SA 4.0, projected AI driving line';
end
save('replay.mat','r','c','-v7');
fid=fopen(traceFile,'w'); assert(fid>=0);
fprintf(fid,'time_s,x_m,y_m,speed_mps,pack_power_w,soc,pack_voltage_v,pack_current_a,pack_temp_c,motor_temp_c,inverter_temp_c\n');
fclose(fid);
dlmwrite(traceFile,[r.time,r.states(:,1:2),r.vehicle(:,1),r.battery(:,[4 1 2 3 8 6 7])], ...
    '-append','delimiter',',','precision','%.12g');
fprintf('Final driver progress %.3f / %.3f m. Score gates separately.\n',r.routeArc(end),route(end,1));
end
