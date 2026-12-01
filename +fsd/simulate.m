function [r,c] = simulate(model,scenario,settings)
% Same public vehicle observations as FS_EV plus native boundary channels.
arguments
    model (1,1) string
    scenario (1,1) string
    settings.Duration (1,1) double = NaN
    settings.MaxStep (1,1) double = NaN
    settings.Preload (1,1) double = NaN
    settings.MotorScale (1,1) double = 1
    settings.LoadScale (1,1) double = 1
    settings.SpringScale (1,1) double = 1
    settings.PreserveSpringPreload (1,1) double = 0
    settings.ShaftLag (1,1) double = NaN
end
workspace=get_param(model,'ModelWorkspace');
overrides=struct();
if hasVariable(workspace,'DesignOverrides'), overrides=getVariable(workspace,'DesignOverrides'); end
if scenario=="Coast"
    c=fsd.config("Braking",overrides);
    c.scenario=scenario;
    c.scenarioID=99; % driver kernel returns zero requests for unused IDs
    c.duration=4;
elseif scenario=="Static" || startsWith(scenario,"Corner_") || scenario=="LostContact"
    c=fsd.config("Acceleration",overrides);
    c.scenario=scenario;
    c.duration=3;
    c.scenarioID=100;
    if scenario=="LostContact", c.scenarioID=105; end
    if startsWith(scenario,"Corner_")
        tags=["FL","FR","RL","RR"];
        i=find(tags==extractAfter(scenario,"Corner_"));
        assert(isscalar(i),'Unknown corner %s.',scenario);
        c.scenarioID=100+i;
    end
else
    c=fsd.config(scenario,overrides);
end
onCourse=hasVariable(workspace,'CourseRoute');
if onCourse
    assert(scenario=="Acceleration",'The Full course driver requires the standing scenario.');
    c=fsd.courseScenario(c,getVariable(workspace,'CourseRoute'),settings.Duration);
elseif ~isnan(settings.Duration)
    c.duration=settings.Duration;
end
step=settings.MaxStep;
if isnan(step), step=c.native.mainMaxStep; end
preload=settings.Preload;
if isnan(preload), preload=c.native.preloadNominal; end
lag=settings.ShaftLag;
if isnan(lag), lag=c.native.shaftInputFilter; end
assert(isfinite(lag) && lag>0,'Shaft actuation lag must be positive.');
assert(isfinite(settings.SpringScale) && settings.SpringScale>0, ...
    'Front spring stiffness scale must be positive and finite.');
assert(ismember(settings.PreserveSpringPreload,[0 1]), ...
    'PreserveSpringPreload must be 0 or 1.');
in=Simulink.SimulationInput(model);
rotorOmega=c.initial(23)*c.p.gearRatio*c.p.chainRatio;
vars={'Scenario','ReducedInitial','ElectricalInitial','RearInitialOmega','RotorInitialOmega','BodyInitialSpeed', ...
    'LSDPreload','MotorScale','LoadScale','SpringScale','PreserveSpringPreload','ShaftInputFilter'};
values={c.scenarioID,c.initial([1:22 25:30]),[c.initial(21:22);c.initial(25:30)], ...
    c.initial(23),rotorOmega,c.initial(7),preload,settings.MotorScale,settings.LoadScale,settings.SpringScale, ...
    settings.PreserveSpringPreload,lag};
for i=1:numel(vars)
    in=in.setVariable(vars{i},values{i},'Workspace',model);
end
in=in.setModelParameter('StopTime',num2str(c.duration,16),'MaxStep',num2str(step,16));
fprintf('[%s] SIM %s %s duration=%g MaxStep=%g preload=%g motor=%g load=%g spring=%g\n', ...
    string(datetime('now')),model,scenario,c.duration,step,preload,settings.MotorScale,settings.LoadScale,settings.SpringScale);
out=sim(in);
assert(isempty(out.ErrorMessage),'Simulink returned %s',out.ErrorMessage);
diagnostics=out.SimulationMetadata.ExecutionInfo.WarningDiagnostics;
r.startWarnings=strings(0,1);
for i=1:numel(diagnostics)
    item=diagnostics(i);
    if strcmp(item.SimulationPhase,'Initialization') || ...
            (isscalar(item.SimulationTime) && item.SimulationTime<=1e-8)
        r.startWarnings(end+1,1)=strtrim(string(evalc('disp(item.Diagnostic)')));
    end
end
c.native.shaftLagActual=lag;
[t,ix]=unique(out.states.Time(:),'last');
assert(t(1)==0 && abs(t(end)-c.duration)<1e-8,'Simulation ended before requested time.');
r.time=t;
keys=["states","vehicle","environment","tires","battery","motor","brakeTorques", ...
    "nativeOmega","nativeTorque","driveCommands","driveTorques","aerodynamics","suspension","kinematics"];
if endsWith(model,"_Full")
    keys=[keys,"nativeWrench","hubMotion","chassisMotion","rackMotion","springMotion", ...
        "requestedWrenches","appliedWrenches"];
    ws=get_param(model,'ModelWorkspace');
    nominal=evalin(ws,'SpringNominalLengths');
    natural=evalin(ws,'SpringNaturalLengths');
    c.native.springNominal=nominal.';
    if settings.PreserveSpringPreload==1
        natural(1:2)=nominal(1:2)+(natural(1:2)-nominal(1:2))/settings.SpringScale;
    end
    c.native.springNatural=natural.';
    c.native.springScaleActual=settings.SpringScale;
    c.native.springPreloadCompensated=logical(settings.PreserveSpringPreload);
end
for name=keys
    signal=out.get(name);
    count=numel(signal.Time);
    if signal.IsTimeFirst
        data=reshape(signal.Data,count,[]);
    else
        data=reshape(signal.Data,[],count).';
    end
    if onCourse && name=="environment"
        r.(name)=fsd.alignCourseCommand(signal.Time,data,t);
    else
        assert(isequal(signal.Time(:),out.states.Time(:)),'Signal %s reported on a different time grid.',name);
        r.(name)=data(ix,:);
    end
    assert(all(isfinite(r.(name)),'all'),'Non-finite values in %s',name);
end
r.differential=[r.nativeOmega(:,4:5),r.nativeOmega(:,4)-r.nativeOmega(:,5)];
end
