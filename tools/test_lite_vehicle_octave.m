function test_lite_vehicle_octave()
% Execute the complete 34-state reduced vehicle as actually authored in
% kernels/*.m. No Simulink, Simscape, model generation or measured car data.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);
addpath(fullfile(root,'kernels'));
p=parameters(fullfile(root,'config','parameters.csv'));
[knc,ref]=kncTable(fullfile(root,'tests','fixtures','synthetic','knc.csv'));
tireMap=dlmread(fullfile(root,'config','tire-example.csv'),',',1,0);
motorMap=dlmread(fullfile(root,'config','motor-efficiency-example.csv'),',',1,0);
c=struct('p',p,'variant',[1 1 1 1 1],'scenarioID',1,'duration',.06, ...
    'initial',zeros(34,1),'knc',knc,'tireMap',tireMap,'motorMap',motorMap);
c.initial(25)=p.socStart;
c.initial(27:29)=25;
maxStep=min(.001,1.8*p.sideJ/ ...
    (2*((p.lsdPre+max(p.lsdDrive,p.lsdCoast)* ...
    (p.torqueMax*p.gearRatio*p.chainRatio/(p.gearEta*p.chainEta)))/p.lsdSmooth)+p.shaftC));
c.step=.001/max(1,ceil(.001/maxStep));
assert(c.step<.0005,'expected original drivetrain stability step');
d0=[0;0;0;-1;ones(4,1);zeros(4,1);0;25];
cases=0;

% True static four-corner gravity/support equilibrium; other slow
% battery energy/thermal states may evolve because auxiliaries consume W.
[dx,obs]=fsd.liteRhs(0,c.initial,c,d0);
near(dx(1:24),zeros(24,1),1e-7,'stationary coupled mechanics');
near(dx(31:34),zeros(4,1),1e-7,'stationary shaft/diff');
massSprung=p.mass-2*(p.muF+p.muR);
near(sum(obs.suspension(:,1)),massSprung*p.g,1e-7,'sprung 6DOF gravity');
near(sum(obs.tires(:,3)),p.mass*p.g,1e-7,'all corner normal loads');
near(obs.driveTorques(1:2),[0;0],1e-12,'zero front traction');
cases=cases+1;

% Localized road input must affect the corresponding unsprung DOF and
% contact loads without instantly directly accelerating the sprung body.
for corner=1:4
    bumped=d0;
    bumped(8+corner)=.01;
    [rate,seen]=fsd.liteRhs(0,c.initial,c,bumped);
    desired=p.tireK*.01;
    near(seen.tires(corner,3)-obs.tires(corner,3),desired,1e-7,'road normal load');
    near(rate(16+corner)-dx(16+corner),desired/ ...
        (p.muF*(corner<=2)+p.muR*(corner>=3)),1e-7,'upright contact acceleration');
    near(rate(7:12),dx(7:12),1e-10,'no artificial direct body impulse');
    other=setdiff(1:4,corner);
    near(seen.tires(other,3),obs.tires(other,3),1e-7,'other three normal loads');
    cases=cases+1;
end

% Spring reaction is equal and opposite in full 6DOF vertical force and
% the individual unsprung hub's vertical equation.
lifted=c.initial;
lifted(13)=.01;
[rFL,sFL]=fsd.liteRhs(0,lifted,c,d0);
lifted=c.initial;
lifted(14)=.01;
[rFR,sFR]=fsd.liteRhs(0,lifted,c,d0);
if ~(rFL(9)>dx(9) && rFR(9)>dx(9) && rFL(10)*rFR(10)<0)
    error('spring chassis heave/roll bilateral causality absent');
end
if ~(sFL.suspension(1,1)>obs.suspension(1,1) && ...
        sFR.suspension(2,1)>obs.suspension(2,1))
    error('front spring rebound/roll reaction missing');
end
cases=cases+1;

% Steering force enters corner FY and vehicle yaw torque.
steady=c.initial;
steady(7)=12;
steady(21:24)=12/p.radius;
steady(31:32)=12/p.radius;
turn=d0;
turn(3)=.1;
[~,steer]=fsd.liteRhs(0,steady,c,turn);
if abs(steer.tires(1,2))+abs(steer.tires(2,2))<=1 || ...
        any(~isfinite(steer.body))
    error('front steering has no tire/vehicle response');
end
cases=cases+1;

% Two independent driven rear halfshafts, mechanically locked by each
% of the three selectable LSD laws; zero drive at FL/FR.
for mode=1:3
    c.variant(1)=mode;
    separated=c.initial;
    separated(31:32)=[18;8];
    separated(23:24)=[13;13];
    driveInput=d0;
    driveInput(1)=0.7;
    [rates,seen]=fsd.liteRhs(0,separated,c,driveInput);
    if ~(seen.differential(4)>0 && seen.differential(5)>0 && ...
            rates(31)<rates(32))
        error('LSD slip must dissipate and counteract differential speed (%d)',mode);
    end
    near(seen.driveTorques(1:2),zeros(2,1),1e-12,'RWD only');
    near(seen.driveTorques(3:4),seen.shaftTorques,1e-8,'shaft/rear wheel');
    if mode==3
        % The torque-biasing candidate has no active lock without an
        % applied carrier torque. It is an explicit model limitation.
        [~,zeroDrive]=fsd.liteRhs(0,separated,c,d0);
        near(zeroDrive.differential(4),0,1e-12,'drive-dependent LSD zero input');
    end
    cases=cases+1;
end

% Actual finite transient integration of *all* 34 mechanically and
% electrically coupled states. Avoid claiming an event completed:
% these short fixtures exercise the numerical integration path.
for scenario=1:8
    c.scenarioID=scenario;
    c.initial(7)=0;
    if ismember(scenario,[2 3 4 5 6 8])
        speed=[0 18 12 8 8 8 0 8];
        c.initial(7)=speed(scenario);
    end
    c.initial(21:24)=c.initial(7)/p.radius;
    c.initial(31:32)=c.initial(7)/p.radius;
    c.variant=[1 1 1 1 1];
    r=fsd.liteRun(c,struct('Duration',.035,'SampleEvery', ...
        max(1,round(.008/c.step))));
    if ~all(isfinite(r.states(:))) || ~all(isfinite(r.tires(:))) || ...
            numel(r.time)<2 || size(r.states,2)~=34
        error('simulated Lite scenario %d lost states or finite physical signals',scenario);
    end
    near(r.time(end),.035,1e-11,'complete short simulation horizon');
    cases=cases+1;
end

% Confirm non-equilibrium road force actually propagates to heave/roll
% over time (not just an RHS difference) with fixed left-front road step.
c.scenarioID=1;
c.variant=[1 1 1 1 1];
c.initial(7)=0;
c.initial(21:24)=0;
c.initial(31:32)=0;
base=fsd.liteRun(c,struct('Duration',.06,'SampleEvery',100, ...
    'DriverFcn',@(t,id) d0));
step=d0;step(9)=.01;
bump=fsd.liteRun(c,struct('Duration',.06,'SampleEvery',100, ...
    'DriverFcn',@(t,id) step));
if ~(abs(bump.states(end,4)-base.states(end,4))>1e-9 && ...
        abs(bump.states(end,3)-base.states(end,3))>1e-9)
    error('road step did not propagate into 6DOF sprung body response');
end
cases=cases+1;

% The actual pinned native kinematics dataset was supplied for the
% K&C-profile path; verify the zero-bump center before mode 2.
near(knc(ref,4),0,1e-12,'native KNC neutral spring stroke');
c.variant=[2 1 2 2 1];
[~,obKnc]=fsd.liteRhs(0,c.initial,c,d0);
if any(~isfinite(obKnc.suspension(:)))
    error('non-finite actual KNC mode response');
end
cases=cases+1;

% Three complete, independently switchable drivetrain/tire/K&C/pack
% profiles must each execute the SAME 34-state coupled transient backend.
profiles=[1 1 1 1 1;2 2 2 2 3;3 3 3 2 2];
for variant=1:3
    c.variant=profiles(variant,:);
    c.scenarioID=4;
    c.initial(7)=8;
    c.initial(21:24)=8/p.radius;
    c.initial(31:32)=8/p.radius;
    r=fsd.liteRun(c,struct('Duration',.025,'SampleEvery', ...
        max(1,round(.01/c.step))));
    if ~(numel(r.time)>=2 && all(isfinite(r.states(:))) && ...
            all(isfinite(r.motor(:))) && all(isfinite(r.battery(:))))
        error('Lite complete variant %d did not integrate',variant);
    end
    near(r.time(end),.025,1e-11,'variant horizon');
    cases=cases+1;
end

fprintf('PASS: %d portable 34-state coupled Lite vehicle runtime cases.\n',cases);
% Exercise the sampled driver through the normal RK4 integration loop.
c.variant=[1 1 1 1 1];
c.initial=zeros(34,1); c.initial(25)=p.socStart; c.initial(27:29)=25;
route=[0 20 30 4;10 20 40 4;20 20 50 0];
r=fsd.liteRun(c,struct('Route',route,'Duration',.05,'SampleEvery',1));
near(r.states(1,[1 2 6]),[20 30 pi/2],1e-10,'course start transform');
assert(r.states(end,2)>30 && max(abs(r.environment(:,3)))<1e-6);
assert(all(r.environment(:,4)==4),'Course speed command lost during integration');
x0=r.states(1,:).';
x0(1)=x0(1)+1;
offset=fsd.liteRun(c,struct('Route',route,'X0',x0,'Duration',.025,'SampleEvery',1));
assert(offset.environment(1,3)>0,'Offset right must steer left');
fprintf('PASS: sampled Lite route integration and lateral offset steering.\n');
fprintf('Scope: eight SHORT scenario segments; no completed race events or Simscape Full compilation.\n');
end

function p=parameters(filename)
fid=fopen(filename,'r');assert(fid>=0,'missing parameters');
cleaner=onCleanup(@() fclose(fid));
fgetl(fid);
p=struct;
while true
    line=fgetl(fid);
    if ~ischar(line),break;end
    pieces=strsplit(line,',');
    if numel(pieces)>=2
        key=strtrim(pieces{1});value=str2double(pieces{2});
        assert(isfinite(value),'nonfinite parameter');
        p.(key)=value;
    end
end
end

function [knc,neutral]=kncTable(filename)
fid=fopen(filename,'r');assert(fid>=0,'missing pinned KNC fixture');
cleaner=onCleanup(@() fclose(fid));
table=textscan(fid,'%s%f%f%f%f%f','HeaderLines',1,'Delimiter',',');
labels=table{1};
f=find(strcmp(labels,'Front'));
b=find(strcmp(labels,'Rear'));
assert(numel(f)==53 && numel(b)==53,'pinned KNC length changed');
z=table{2}(f);
near(z,table{2}(b),1e-12,'front/rear bump alignment');
front=[table{3}(f),table{4}(f),table{5}(f)];
rear=[table{3}(b),table{4}(b),table{5}(b)];
knc=[z front gradient(front(:,3),z(2)-z(1)) ...
    rear gradient(rear(:,3),z(2)-z(1))];
neutral=find(abs(z)<1e-12);
end

function near(value,target,tol,description)
if numel(value)~=numel(target) || any(abs(value(:)-target(:))>tol)
    error('%s: mismatch (max %.10g)',description,max(abs(value(:)-target(:))));
end
end
