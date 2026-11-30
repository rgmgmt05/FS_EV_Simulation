function model = fs_select(profile,scenario,persist)
% Change the model-workspace profile and scenario, optionally saving the SLX.
if nargin<3, persist=false; end
c=fs_config(profile,scenario);
model='FS_EV';
file=fullfile(c.root,'models',[model '.slx']);
if ~bdIsLoaded(model)
    if isfile(file)
        load_system(file);
    else
        fs_build(profile);
    end
end
assert(strcmpi(get_param(model,'FileName'),file),'A different FS_EV model is loaded.');
workspace=get_param(model,'ModelWorkspace');
assert(isequal(getVariable(workspace,'ParameterNames'),c.parameters.name),'Parameter names changed. Run fs_build to regenerate.');
ws=get_param(model,'ModelWorkspace');
assignin(ws,'P',c.parameters.value);
assignin(ws,'Cfg',c.variant);
assignin(ws,'Scenario',c.scenarioID);
assignin(ws,'X0',c.initial);
assignin(ws,'KNC',c.knc);
assignin(ws,'TireMap',c.tireMap);
assignin(ws,'MotorMap',c.motorMap);
set_param(model,'StopTime',num2str(c.duration),'FixedStep',num2str(c.step,16));
sinks=find_system(model,'SearchDepth',1,'BlockType','ToWorkspace');
for i=1:numel(sinks)
    set_param(sinks{i},'Decimation',num2str(round(0.010/c.step)));
end
if persist, save_system(model,file); end
end
