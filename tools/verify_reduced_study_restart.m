function verify_reduced_study_restart(routeFile,folder)
% Measure the documented Fast Restart path for a common tunable model.
folder=fsd.outputFolder(folder);
route=fsd.readCourse(routeFile);
nominal=fs_config("Detailed","Acceleration");
modified=fs_config("Detailed","Acceleration",struct('chainRatio',1.1*nominal.p.chainRatio));
configs=[nominal modified];
step=min([configs.step]);
model=fs_build("Detailed",Folder=folder,Route=route,Duration=8);
cleanup=onCleanup(@()close_system(model,0));
% Configure the common solver before compilation. R2025b treats applying a
% FixedStep override on the second SimulationInput as a run-time change.
set_param(getActiveConfigSet(model),'FixedStep',num2str(step,16));
for i=2:-1:1
    in(i)=Simulink.SimulationInput(model);
    in(i)=in(i).setVariable('P',configs(i).parameters.value,'Workspace',model);
end
started=tic;
separate=sim(in,UseFastRestart="off");
separateSeconds=toc(started);
started=tic;
out=sim(in,UseFastRestart="on");
restartSeconds=toc(started);
errors=struct('separate',{string({separate.ErrorMessage})},'restart',{string({out.ErrorMessage})});
writelines(jsonencode(errors,PrettyPrint=true),fullfile(folder,'fast-restart-diagnostic.json'));

channels=["states","battery","environment"];
delta=zeros(numel(configs),numel(channels));
for i=1:numel(configs)
    assert(isempty(separate(i).ErrorMessage) && isempty(out(i).ErrorMessage), ...
        'Case %d failed. Separate: %s. Fast Restart: %s',i,separate(i).ErrorMessage,out(i).ErrorMessage);
    for j=1:numel(channels)
        ref=separate(i).get(channels(j));
        test=out(i).get(channels(j));
        assert(isequal(ref.Time,test.Time) && isequal(size(ref.Data),size(test.Data)), ...
            'Fast Restart changed timestamps or dimensions for %s.',channels(j));
        delta(i,j)=max(abs(ref.Data(:)-test.Data(:)));
    end
end
assert(all(delta<1e-10,'all'),'Fast Restart changed the reduced vehicle histories.');
designEffect=max(abs(out(1).states.Data-out(2).states.Data),[],'all');
assert(designEffect>1e-3,'The chain ratio was not applied to the running model.');
report=struct('revision',getenv('GITHUB_SHA'),'matlab',version,'solver_step_s',step, ...
    'individual_s',separateSeconds,'fast_restart_s',restartSeconds,'channels',channels, ...
    'max_abs_error',delta,'design_state_max_difference',designEffect);
writelines(jsonencode(report,PrettyPrint=true),fullfile(folder,'fast-restart.json'));
end
