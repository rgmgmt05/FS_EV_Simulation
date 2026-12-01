function fig=fs_workbench(opts)
% Configure, simulate, score and compare Formula Student competition runs.
arguments
    opts.OutputFolder (1,1) string = ""
end
root=string(fileparts(mfilename('fullpath')));
output=opts.OutputFolder;
if output=="", output=fullfile(root,"results","session-workbench"); end
output=fsd.outputFolder(output);
cfg=fs_config("Baseline","Acceleration");
keys=["chainRatio";"gearRatio";"springF";"springR";"lsdPre";"lsdVisc";"lsdTBR"];
spec=cfg.parameters(ismember(cfg.parameters.name,keys),:);
values=spec(:,{'name','unit','value'});
defaults=values.value;
fig=uifigure('Name','FS EV | Competition workbench','Tag','FSWorkbench', ...
    'Position',[75 75 1080 740]);
layout=uigridlayout(fig,[6 1],'RowHeight',{38,'1.1x',42,'1x',42,36});
setup=uigridlayout(layout,[1 8],'ColumnWidth',{38,'1.4x',42,'1x',54,'1x',125,112});
uilabel(setup,'Text','Event');
event=uidropdown(setup,'Items',{'75 m acceleration','Skidpad','Autocross','Endurance'}, ...
    'ItemsData',{'acceleration','skidpad','autocross','endurance'},'Tag','EventSelection', ...
    'ValueChangedFcn',@changeEvent);
uilabel(setup,'Text','Profile');
profiles=readtable(fullfile(root,'config','profiles.csv'),'TextType','string');
profile=uidropdown(setup,'Items',cellstr(profiles.profile),'Tag','ProfileSelection');
uilabel(setup,'Text','Backend');
backend=uidropdown(setup,'Items',{'Lite','Simulink','Full'},'Tag','BackendSelection', ...
    'ValueChangedFcn',@changeBackend);
courseButton=uibutton(setup,'Text','Choose course','ButtonPushedFcn',@chooseCourse);
runButton=uibutton(setup,'Text','Run event','Tag','RunEvent','ButtonPushedFcn',@runEvent);
parameters=uitable(layout,'Tag','VehicleParameters','Data',values, ...
    'ColumnName',{'Design parameter','Unit','Value'},'ColumnEditable',[false false true], ...
    'ColumnWidth',{220,130,'auto'});
studyControls=uigridlayout(layout,[1 6],'ColumnWidth',{98,150,'1x',155,114,105});
uilabel(studyControls,'Text','Sweep parameter');
studyKey=uidropdown(studyControls,'Items',cellstr(values.name),'Value','chainRatio','Tag','StudyParameter');
studyValues=uieditfield(studyControls,'text','Value','3.4, 3.74','Tag','StudyValues', ...
    'Tooltip','Comma-separated candidate values in the parameter units');
energyCap=uieditfield(studyControls,'text','Placeholder','Energy cap (kJ, optional)', ...
    'Tag','StudyEnergyLimit','Tooltip','Leave empty for an unconstrained study');
studyButton=uibutton(studyControls,'Text','Run design study','Tag','RunStudy','ButtonPushedFcn',@runStudy);
uibutton(studyControls,'Text','Open study','ButtonPushedFcn',@(~,~)fs_study_app());

data=table('Size',[0 5],'VariableTypes',{'string','string','string','double','double'}, ...
    'VariableNames',{'Event','Backend','Status','Time_s','NetPackEnergy_kJ'});
results=uitable(layout,'Tag','CompetitionResults','Data',data, ...
    'ColumnName',{'Event','Backend','Status','Scored time (s)','Net pack energy (kJ)'});
review=uigridlayout(layout,[1 6],'ColumnWidth',{105,105,'1x','1x',125,128});
uibutton(review,'Text','Load examples','Tag','LoadExamples','ButtonPushedFcn',@loadExamples);
uibutton(review,'Text','Load run','ButtonPushedFcn',@loadRun);
runA=uidropdown(review,'Items',{'Run A'},'Enable','off','Tag','CompareRunA');
runB=uidropdown(review,'Items',{'Run B'},'Enable','off','Tag','CompareRunB');
compareButton=uibutton(review,'Text','Compare in 3D','Tag','CompareResults','Enable','off', ...
    'ButtonPushedFcn',@compare);
uibutton(review,'Text','Open reduced model','ButtonPushedFcn',@openReduced);
status=uilabel(layout,'Tag','WorkbenchStatus','Text','Built-in synthetic examples use provisional vehicle data.');
courseFile=""; routeFile="";
replays=strings(0,1);
fullCase="";
fullTimer=[];
fig.CloseRequestFcn=@closeWorkbench;
changeEvent();

    function changeEvent(varargin)
        courseFile=""; routeFile="";
        enabled=event.Value~="acceleration";
        courseButton.Enable=enabled;
        studyButton.Enable=~strcmp(backend.Value,'Full');
        status.Text='Built-in competition example selected.';
    end

    function changeBackend(varargin)
        studyButton.Enable=~strcmp(backend.Value,'Full');
        if strcmp(backend.Value,'Full')
            profile.Value='Detailed';
            profile.Enable='off';
            status.Text='Full runs in the guarded Windows worker. Review saved replays on any host.';
        else
            profile.Enable='on';
        end
    end

    function chooseCourse(~,~)
        [file,folder]=uigetfile('*.json','Choose timing and event JSON');
        if isequal(file,0), return; end
        [route,routeFolder]=uigetfile('*.csv','Choose the matching route CSV');
        if isequal(route,0), return; end
        courseFile=string(fullfile(folder,file));
        routeFile=string(fullfile(routeFolder,route));
        status.Text="Custom course: "+string(file);
    end

    function candidate=overrides()
        staged=parameters.Data;
        changed=staged.value~=defaults;
        candidate=struct();
        if any(changed)
            candidate=cell2struct(num2cell(staged.value(changed)),cellstr(staged.name(changed)),1);
        end
    end

    function runEvent(~,~)
        if strcmp(backend.Value,'Full')
            try
                startFull();
            catch problem
                status.Text=problem.message;
            end
            return
        end
        dialog=uiprogressdlg(fig,'Title','Competition simulation','Indeterminate','on');
        cleanup=onCleanup(@()delete(dialog));
        folder=string(tempname(output));
        try
            fs_event_run(string(event.Value),folder,Backend=string(backend.Value),Profile=string(profile.Value), ...
                Parameters=overrides(),CourseFile=courseFile,RouteFile=routeFile);
            addRun(folder);
        catch problem
            status.Text=problem.message;
        end
    end

    function startFull()
        assert(ispc,'Full live runs require the guarded Windows worker. Saved Full runs can be replayed here.');
        request=struct('event',string(event.Value),'parameters',overrides(),'timing',courseFile,'route',routeFile);
        jobInput=string(tempname(output))+".json";
        writelines(jsonencode(request),jobInput);
        matlab=fullfile(matlabroot,'bin','matlab.exe');
        text=fsd.pythonTool("gate_b.py",["--suite";"full-event";"--event-request";jobInput; ...
            "--matlab";string(matlab);"--detach"]);
        capture=regexp(text,'(?m)^Evidence folder: ([^\r\n]+)','tokens','once');
        assert(~isempty(capture),'The worker did not return its evidence folder.');
        fullCase=string(capture{1});
        status.Text="Full queued | "+fullCase;
        runButton.Enable='off';
        fullTimer=timer(ExecutionMode="fixedSpacing",Period=1,TimerFcn=@fullProgress);
        start(fullTimer);
    end

    function fullProgress(~,~)
        file=fullfile(fullCase,'progress.json');
        if ~isfile(file), return; end
        try
            progress=jsondecode(fileread(file));
        catch
            return
        end
        state=string(progress.status);
        status.Text="Full "+state+" | "+fullCase;
        if ismember(state,["QUEUED","STARTING","RUNNING","COLLECTING"]), return; end
        stopPolling();
        runButton.Enable='on';
        if state=="PASS"
            folder=fullfile(fullCase,'checkout','results','native-coupling','full-event');
            try
                addRun(folder);
            catch problem
                status.Text=problem.message;
            end
        end
    end

    function stopPolling()
        if ~isempty(fullTimer) && isvalid(fullTimer)
            stop(fullTimer);
            delete(fullTimer);
        end
        fullTimer=[];
    end

    function closeWorkbench(~,~)
        stopPolling();
        delete(fig);
    end

    function runStudy(~,~)
        assert(~strcmp(backend.Value,'Full'),'Use Lite or reduced Simulink for an interactive sweep.');
        dialog=uiprogressdlg(fig,'Title','Competition design study','Indeterminate','on');
        cleanup=onCleanup(@()delete(dialog));
        try
            samples=str2double(strip(split(string(studyValues.Value),",")));
            assert(numel(samples)>=2 && all(isfinite(samples)),'Enter at least two finite candidate values.');
            limit=Inf;
            cap=strip(string(energyCap.Value));
            if cap~=""
                limit=str2double(cap);
                assert(isfinite(limit) && limit>=0,'Enter a nonnegative energy cap in kJ.');
            end
            base=overrides();
            base.(studyKey.Value)=samples(1);
            candidates=struct2table(repmat(base,numel(samples),1));
            candidates.(studyKey.Value)=samples;
            folder=string(tempname(output));
            timing=courseFile; route=routeFile;
            if timing==""
                inputs=fsd.outputFolder(string(tempname(output)));
                [timing,route]=fsd.prepareEvent(string(event.Value),inputs);
            end
            definition=jsondecode(fileread(timing));
            assert(string(definition.event)==string(event.Value),'Event JSON does not match the selection.');
            study=fs_course_study(route,timing,candidates,folder, ...
                Backend=string(backend.Value),Profile=string(profile.Value),EnergyLimit_kJ=limit);
            fs_study_app(folder);
            status.Text=sprintf('%d of %d designs feasible. %s',nnz(study.Feasible),height(study),folder);
        catch problem
            status.Text=problem.message;
        end
    end

    function loadExamples(~,~)
        names=["acceleration","skidpad","autocross","endurance"];
        for name=names
            folder=fullfile(root,'examples','competition',name);
            if isfile(fullfile(folder,'replay.mat')), addRun(folder); end
        end
        native=fullfile(root,'examples','competition','native-acceleration');
        if isfile(fullfile(native,'replay.mat')), addRun(native); end
        if isempty(replays), status.Text='Use Run event to generate a replay.'; end
    end

    function loadRun(~,~)
        folder=uigetdir(output,'Choose a scored run folder');
        if isequal(folder,0), return; end
        try
            addRun(string(folder));
        catch problem
            status.Text=problem.message;
        end
    end

    function addRun(folder)
        file=fullfile(folder,'replay.mat');
        assert(isfile(file),'The selected folder lacks replay.mat.');
        if ismember(file,replays), return; end
        score=jsondecode(fileread(fullfile(folder,'score.json')));
        saved=load(file,'r');
        elapsed=NaN;
        if isfield(score,'time_75m_s') && isscalar(score.time_75m_s)
            elapsed=score.time_75m_s;
        elseif isfield(score,'penalized_s')
            elapsed=score.penalized_s;
        end
        energy=NaN;
        if isfield(score,'net_pack_energy_j') && isscalar(score.net_pack_energy_j)
            energy=score.net_pack_energy_j/1000;
        end
        data(end+1,:)={string(score.event),string(saved.r.backend),string(score.status),elapsed,energy};
        results.Data=data;
        replays(end+1,1)=file;
        labels=cellstr(compose('%d  %s / %s',(1:numel(replays)).',data.Event,data.Backend));
        runA.Items=labels; runA.ItemsData=1:numel(labels); runA.Value=1;
        runB.Items=labels; runB.ItemsData=1:numel(labels); runB.Value=numel(labels);
        runA.Enable='on'; runB.Enable='on'; compareButton.Enable='on';
        status.Text=string(score.status)+" | "+folder;
    end

    function compare(~,~)
        fs_design_app(replays(unique([runA.Value runB.Value],'stable')));
    end

    function openReduced(~,~)
        model=fullfile(root,'models','FS_EV.slx');
        if ~isfile(model)
            status.Text='Generate the reduced diagram with fs_build or use the delivery package.';
            return
        end
        open_system(model);
    end
end
