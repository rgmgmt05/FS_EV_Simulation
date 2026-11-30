function r = liteRun(c,options)
%LITERUN Simscape-independent four-wheel 34-state FS EV transient.
%
% r = fsd.liteRun(fs_config("Baseline","Bump"),struct("Duration",2))
%
% Reuses the EXACT established MATLAB vehicle kernels, including 6DOF
% chassis, four unsprung heave and wheel-spin coordinates, independent
% RL/RR shafts, mechanical LSD and the pack. Explicit RK4 is appropriate
% here only at the established stiffness-constrained fs_config step.
% This is reduced-order K&C; a high-fidelity native Multibody Full remains
% a separate, unverified model.
if nargin<2, options=struct(); end
root=fileparts(fileparts(mfilename('fullpath')));
previous=path;
cleanup=onCleanup(@() path(previous));
addpath(fullfile(root,'kernels'));
assert(isfield(c,'p') && isfield(c,'variant') && isfield(c,'knc') && ...
    isfield(c,'motorMap') && isfield(c,'tireMap') && isfield(c,'initial'), ...
    'Lite requires an fs_config-compatible physical input.');
duration=pick(options,'Duration',c.duration);
step=pick(options,'Step',c.step);
sampleEvery=pick(options,'SampleEvery',max(1,round(0.01/step)));
initial=pick(options,'X0',c.initial);
driverFcn=pick(options,'DriverFcn',[]);
progressFcn=pick(options,'ProgressFcn',[]);
route=pick(options,'Route',[]);
progress=0;
heldCommand=[];
if ~isempty(route)
    assert(isempty(driverFcn) && size(route,2)==4 && size(route,1)>=2 && ...
        all(isfinite(route(:))) && route(1,1)==0 && all(diff(route(:,1))>0) && ...
        all(hypot(diff(route(:,2)),diff(route(:,3)))>0) && all(route(:,4)>=0), ...
        'Route must contain increasing arc, x, y and nonnegative speed.');
    if ~isfield(options,'X0')
        initial(1:2)=route(1,2:3);
        initial(6)=atan2(route(2,3)-route(1,3),route(2,2)-route(1,2));
    end
end
assert(isscalar(duration) && isfinite(duration) && duration>0 && ...
       isscalar(step) && isfinite(step) && step>0 && step<=c.step*(1+1e-12), ...
       'Lite RK4 step must satisfy the existing stiffness stability limit.');
assert(isscalar(sampleEvery) && sampleEvery>=1 && sampleEvery==floor(sampleEvery), ...
       'SampleEvery must be a positive integer.');
assert(numel(initial)==34 && all(isfinite(initial)), ...
       'Lite initial state must have 34 finite entries.');
if ~isempty(driverFcn)
    assert(isa(driverFcn,'function_handle'),'DriverFcn must be a function handle.');
end

steps=ceil(duration/step);
dt=duration/steps;
driverStride=max(1,round(0.02/dt));
progressStride=max(1,ceil(steps/100));
count=1+floor(steps/sampleEvery)+double(mod(steps,sampleEvery)~=0);
t=zeros(count,1);
state=zeros(count,34);
bodyObs=zeros(count,9);
contact=zeros(count,24);
suspensionObs=zeros(count,20);
kinematicsObs=zeros(count,20);
diffObs=zeros(count,9);
motorObs=zeros(count,6);
batteryObs=zeros(count,12);
driverObs=zeros(count,14);
routeArc=zeros(count,1);
driveObs=zeros(count,4);
brakeObs=zeros(count,4);
chainObs=zeros(count,2);
shaftObs=zeros(count,2);
aeroObs=zeros(count,3);

x=initial(:);
idx=0;
for k=0:steps
    if ~isempty(progressFcn) && (mod(k,progressStride)==0 || k==steps)
        progressFcn(k/steps,k*dt);
    end
    if ~isempty(route) && mod(k,driverStride)==0
        [steer,speed,progress]=fsd.courseCommand(x([1 2 6 7]).',progress,route, ...
            c.p.a+c.p.b,c.p.maxSteer,8);
        heldCommand=[0;0;steer;speed;ones(4,1);zeros(5,1);25];
    end
    if mod(k,sampleEvery)==0 || k==steps
        idx=idx+1;
        tk=k*dt;
        d=input(tk);
        [~,obs]=fsd.liteRhs(tk,x,c,d);
        t(idx)=tk;
        state(idx,:)=x.';
        bodyObs(idx,:)=obs.body(:).';
        contact(idx,:)=obs.tires(:).';
        suspensionObs(idx,:)=obs.suspension(:).';
        kinematicsObs(idx,:)=obs.kinematics(:).';
        diffObs(idx,:)=obs.differential(:).';
        motorObs(idx,:)=obs.motor(:).';
        batteryObs(idx,:)=obs.battery(:).';
        driverObs(idx,:)=d(:).';
        routeArc(idx)=progress;
        driveObs(idx,:)=obs.driveTorques(:).';
        brakeObs(idx,:)=obs.brakes(:).';
        chainObs(idx,:)=obs.chain(:).';
        shaftObs(idx,:)=obs.shaftTorques(:).';
        aeroObs(idx,:)=obs.aerodynamics(:).';
    end
    if k==steps, break; end
    tk=k*dt;
    d1=input(tk);
    k1=fsd.liteRhs(tk,x,c,d1);
    d2=input(tk+0.5*dt);
    k2=fsd.liteRhs(tk+0.5*dt,x+0.5*dt*k1,c,d2);
    k3=fsd.liteRhs(tk+0.5*dt,x+0.5*dt*k2,c,d2);
    d4=input(tk+dt);
    k4=fsd.liteRhs(tk+dt,x+dt*k3,c,d4);
    x=x+(dt/6)*(k1+2*k2+2*k3+k4);
    assert(all(isfinite(x)),'Lite integration diverged at t=%g s.',tk+dt);
end
assert(idx==count,'Lite output sample count error.');
r=struct('time',t,'states',state,'vehicle',bodyObs, ...
    'tires',contact,'suspension',suspensionObs, ...
    'kinematics',kinematicsObs,'differential',diffObs, ...
    'motor',motorObs,'battery',batteryObs,'environment',driverObs, ...
    'driveTorques',driveObs,'brakeTorques',brakeObs,'chain',chainObs, ...
    'shaftTorques',shaftObs,'aerodynamics',aeroObs, ...
    'step',dt,'method','RK4_REDUCED_34STATE', ...
    'physical_scope','SIMSCAPE_FREE_KNC_APPROXIMATION');
if ~isempty(route)
    r.routeArc=routeArc;
    r.driverPeriod=driverStride*dt;
end
    function d=input(tNow)
        if ~isempty(heldCommand)
            d=heldCommand;
        elseif isempty(driverFcn)
            d=driver(tNow,c.scenarioID);
        else
            d=driverFcn(tNow,c.scenarioID);
        end
        d=d(:);
        assert(numel(d)==14 && all(isfinite(d)), ...
            'Driver must return 14 finite SI signals.');
    end
end

function v=pick(options,key,default)
if isfield(options,key)
    v=options.(key);
else
    v=default;
end
end
