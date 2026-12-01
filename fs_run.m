function [r,c] = fs_run(profile,scenario,step,opts)
% Run a profile and scenario as per-run overrides of the saved model.
arguments
    profile = "Baseline"
    scenario (1,1) string = "Acceleration"
    step (1,1) double = NaN
    opts.Route (:,4) double = zeros(0,4)
    opts.Folder (1,1) string = ""
    opts.Parameters (1,1) struct = struct()
    opts.Duration (1,1) double = NaN
end
c=fs_config(profile,scenario,opts.Parameters);
if isnan(step), step=c.step; end
assert(isscalar(step) && isfinite(step) && step>0 && step<=c.step, 'Step exceeds the profile stability bound.');
model='FS_EV';
file=fullfile(c.root,'models',[model '.slx']);
if ~isempty(opts.Route)
    c=fsd.courseScenario(c,opts.Route,opts.Duration);
    folder=opts.Folder;
    if folder=="", folder=fullfile(c.root,'results','course-models'); end
    folder=fsd.outputFolder(folder);
    model=fs_build(profile,Folder=folder,Route=opts.Route,Duration=c.duration);
    cleanupCourse=onCleanup(@()close_system(model,0));
    file=fullfile(folder,[model '.slx']);
elseif ~bdIsLoaded(model)
    if isfile(file)
        load_system(file);
    else
        fs_build(profile);
    end
end
assert(strcmpi(get_param(model,'FileName'),file),'A different FS_EV model is loaded.');
workspace=get_param(model,'ModelWorkspace');
assert(isequal(getVariable(workspace,'ParameterNames'),c.parameters.name),'Parameter names changed. Run fs_build to regenerate.');
in=Simulink.SimulationInput(model);
vars={'P','Cfg','Scenario','X0','KNC','TireMap','MotorMap'};
vals={c.parameters.value,c.variant,c.scenarioID,c.initial,c.knc,c.tireMap,c.motorMap};
for i=1:numel(vars)
    in=in.setVariable(vars{i},vals{i},'Workspace',model);
end
in=in.setModelParameter('StopTime',num2str(c.duration),'FixedStep',num2str(step,16));
logDecimation=num2str(max(1,round(0.010/step)));
sinks=find_system(model,'SearchDepth',1,'BlockType','ToWorkspace');
for i=1:numel(sinks)
    decimation=logDecimation;
    if ~isempty(opts.Route) && strcmp(get_param(sinks{i},'VariableName'),'environment')
        decimation='1';
    end
    if ~strcmp(get_param(sinks{i},'Decimation'),decimation)
        in=in.setBlockParameter(sinks{i},'Decimation',decimation);
    end
end
out=sim(in);
assert(isempty(out.ErrorMessage),'Simulink reported %s',out.ErrorMessage);
r.time=out.states.Time(:);
names={'states','vehicle','environment','tires','suspension','kinematics','motor', ...
    'gear','chain','differential','driveTorques','battery','brakeTorques','shaftKinematics','aerodynamics'};
dimensions=[34 9 14 24 20 20 6 2 2 9 4 12 4 4 3];
for i=1:numel(names)
    sig=out.get(names{i});
    n=numel(sig.Time);
    if sig.IsTimeFirst
        samples=reshape(sig.Data,n,[]);
    else
        samples=reshape(sig.Data,[],n).';
    end
    if ~isempty(opts.Route) && strcmp(names{i},'environment')
        samples=fsd.alignCourseCommand(sig.Time,samples,r.time);
    else
        assert(isequal(r.time,sig.Time(:)),'Times differ in %s.',names{i});
    end
    assert(size(samples,2)==dimensions(i),'Unexpected logged size for %s.',names{i});
    r.(names{i})=samples;
end
end
