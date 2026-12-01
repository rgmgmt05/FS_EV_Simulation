function verify_delivery_workbench(output,mode)
% Exercise the same callbacks used by the interactive competition workbench.
output=fsd.outputFolder(output);
fig=fs_workbench(OutputFolder=fullfile(output,"runs"));
cleanup=onCleanup(@()delete(fig));
drawnow;
if mode=="package"
    examples=findall(fig,'Tag','LoadExamples');
    examples.ButtonPushedFcn(examples,[]);
    result=findall(fig,'Tag','CompetitionResults');
    assert(height(result.Data)==5 && all(result.Data.Status=="COMPLETE") && any(result.Data.Backend=="Full"));
    backend=findall(fig,'Tag','BackendSelection');
    backend.Value='Simulink';
    backend.ValueChangedFcn(backend,[]);
    events="acceleration";
else
    events=["acceleration","skidpad","autocross","endurance"];
end
event=findall(fig,'Tag','EventSelection');
run=findall(fig,'Tag','RunEvent');
parameters=findall(fig,'Tag','VehicleParameters');
setup=parameters.Data;
setup.value(setup.name=="chainRatio")=3.5;
parameters.Data=setup;
for name=events
    event.Value=char(name);
    event.ValueChangedFcn(event,[]);
    run.ButtonPushedFcn(run,[]);
end
result=findall(fig,'Tag','CompetitionResults');
status=findall(fig,'Tag','WorkbenchStatus');
assert(all(ismember(events,result.Data.Event)) && all(result.Data.Status=="COMPLETE") && ...
    height(result.Data)==4+2*double(mode=="package"), ...
    'The workbench event action did not record a completed result: %s',string(status.Text));
if mode=="package", assert(result.Data.Backend(end)=="Simulink"); end
files=dir(fullfile(output,'runs','**','replay.mat'));
assert(numel(files)==numel(events));
for file=files.'
    saved=load(fullfile(file.folder,file.name),'c');
    assert(saved.c.p.chainRatio==3.5,'The edited design did not reach the event runner.');
end
drawnow;
exportapp(fig,fullfile(output,'workbench.png'));
action=findall(fig,'Tag','CompareResults');
if mode=="package"
    second=findall(fig,'Tag','CompareRunB');
    second.Value=find(result.Data.Backend=="Full",1);
end
action.ButtonPushedFcn(action,[]);
replay=findall(groot,'Tag','FSDesignReplay');
assert(isscalar(replay) && isscalar(findall(replay,'Tag','ReplayForces2')));
cleanupReplay=onCleanup(@()delete(replay));
drawnow;
inspector=findall(replay,'Tag','OpenInSDI');
inspector.ButtonPushedFcn(inspector,[]);
assert(numel(Simulink.sdi.getAllRunIDs)>=2,'The two workbench runs did not reach SDI.');
exportapp(replay,fullfile(output,'workbench-replay.png'));
if mode=="package"
    backend.Value='Lite';
    backend.ValueChangedFcn(backend,[]);
    event.Value='acceleration';
    constraint=findall(fig,'Tag','StudyEnergyLimit');
    constraint.Value='1000';
else
    event.Value='autocross';
end
event.ValueChangedFcn(event,[]);
study=findall(fig,'Tag','RunStudy');
study.ButtonPushedFcn(study,[]);
browser=findall(groot,'Name','FS EV | competition design study');
assert(isscalar(browser),'The workbench did not open the study browser: %s',string(status.Text));
cleanupBrowser=onCleanup(@()delete(browser));
studyResult=findall(browser,'Tag','StudyResults');
assert(height(studyResult.Data)==2 && all(studyResult.Data.Feasible));
drawnow;
exportapp(browser,fullfile(output,'workbench-study.png'));
studyFile=dir(fullfile(output,'runs','**','study.csv'));
assert(isscalar(studyFile),'Expected one computed design study.');
if mode~="package", copyfile(studyFile.folder,fullfile(output,'example-study')); end
end
