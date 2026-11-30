function test_lite_acceleration_octave()
% Actual full-duration 8 s 34-state reduced EV acceleration integration.
% Uses original Baseline kernels and nominal engineering parameters.
% No Simulink/Simscape compilation, calibration or competition timing claim.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);
addpath(fullfile(root,'kernels'));
p=parameters(fullfile(root,'config','parameters.csv'));
c=struct;
c.p=p;
c.variant=[1 1 1 1 1];
c.scenarioID=1; % 8-second Acceleration
c.duration=8;
c.initial=zeros(34,1);
c.initial(25)=p.socStart;
c.initial(27:29)=25;
c.knc=zeros(2,9); % Unused with cfg(4)=1, analytic linear suspension.
c.tireMap=dlmread(fullfile(root,'config','tire-example.csv'),',',1,0);
c.motorMap=dlmread(fullfile(root,'config','motor-efficiency-example.csv'),',',1,0);
% Fixed step agrees with fs_config's Baseline stability bound. For a
% different profile, fs_config determines its own (possibly finer) step.
carrier=p.torqueMax*p.gearRatio*p.chainRatio/(p.gearEta*p.chainEta);
slopes=[p.lsdVisc,(p.lsdPre+max(p.lsdDrive,p.lsdCoast)*carrier)/p.lsdSmooth, ...
        0.5*carrier*(p.lsdTBR-1)/(p.lsdTBR+1)/p.lsdSmooth];
maxStep=min(.001,1.8*p.sideJ/(2*slopes(1)+p.shaftC));
c.step=.001/max(1,ceil(.001/maxStep));

r=fsd.liteRun(c,struct('Duration',c.duration, ...
    'SampleEvery',max(1,round(.01/c.step))));
assert(abs(r.time(end)-c.duration)<1e-10,'8-second scenario stopped early.');
assert(all(diff(r.time)>0) && size(r.states,2)==34, ...
    'Missing 34-state time history.');
assert(all(isfinite(r.states(:))) && all(isfinite(r.tires(:))), ...
    'Non-finite real integrated vehicle state.');
assert(all(r.driveTorques(:,1:2)==0,'all'), ...
    'Front wheels received traction torque.');
assert(r.states(end,25)<r.states(1,25), ...
    'Acceleration consumed no traction battery charge.');
assert(r.vehicle(end,1)>5,'Acceleration did not attain reasonable finite speed.');
x=r.states(:,1)-r.states(1,1);
index=find(x>=75,1,'first');
time75=NaN;
if ~isempty(index)
    if index==1
        time75=r.time(1);
    else
        time75=r.time(index-1)+(75-x(index-1))* ...
            (r.time(index)-r.time(index-1))/(x(index)-x(index-1));
    end
end
folder=fullfile(root,'results','lite-ci');
if ~exist(folder,'dir'),mkdir(folder);end
fid=fopen(fullfile(folder,'baseline-acceleration-8s.csv'),'w');
assert(fid>=0,'Cannot write acceleration history.');
fprintf(fid,'time_s,world_x_m,speed_mps,soc,terminal_energy_j,yaw_rad,roll_rad\n');
fclose(fid);
samples=[r.time,x,r.vehicle(:,1),r.states(:,25),r.states(:,30), ...
         r.states(:,6),r.states(:,4)];
dlmwrite(fullfile(folder,'baseline-acceleration-8s.csv'),samples, ...
         '-append','delimiter',',','precision','%.12g');
fid=fopen(fullfile(folder,'baseline-acceleration-summary.txt'),'w');
assert(fid>=0,'Cannot write acceleration evidence.');
fprintf(fid,'scope=EIGHT_SECOND_REDUCED_VEHICLE_SYNTHETIC\n');
fprintf(fid,'nominal_profile=Baseline\n');
fprintf(fid,'time_end_s=%.9f\n',r.time(end));
fprintf(fid,'distance_m=%.9f\n',x(end));
fprintf(fid,'speed_end_mps=%.9f\n',r.vehicle(end,1));
fprintf(fid,'soc_end=%.9f\n',r.states(end,25));
fprintf(fid,'time_75m_s=%.9f\n',time75);
fprintf(fid,'event_reached_75m=%d\n',~isnan(time75));
fprintf(fid,'native_multibody_compiled=0\n');
fclose(fid);
fprintf('PASS: fully integrated Baseline Acceleration 8.000 s; final distance %.3f m, speed %.3f m/s, 75m crossing %.3f s.\n', ...
        x(end),r.vehicle(end,1),time75);
fprintf('Scope: full duration of a synthetic reduced scenario only.\n');
end

function p=parameters(filename)
fid=fopen(filename,'r');
assert(fid>=0,'Missing vehicle parameter input.');
cleaner=onCleanup(@() fclose(fid));
fgetl(fid);
p=struct;
while true
    line=fgetl(fid);
    if ~ischar(line),break;end
    parts=strsplit(line,',');
    if numel(parts)>=2
        key=strtrim(parts{1});
        value=str2double(parts{2});
        assert(isfinite(value),'Invalid parameter value.');
        p.(key)=value;
    end
end
end
