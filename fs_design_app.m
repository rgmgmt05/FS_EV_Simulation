function fig = fs_design_app(files)
% Run Lite34 setups and compare two saved Lite, Simulink or Full replays.
if nargin==0, files=strings(0); end
files=string(files);
assert(numel(files)<=2 && all(isfile(files(:))),'Expected up to two existing MAT files.');
root=fileparts(mfilename('fullpath'));
scenarios=readtable(fullfile(root,'config','scenarios.csv'),'Delimiter',',','TextType','string');
profiles=readtable(fullfile(root,'config','profiles.csv'),'Delimiter',',','TextType','string');
baseline=fs_config("Baseline","Bump");
defaults=baseline.p;
fig=uifigure('Name','FS EV | vehicle design comparison','Tag','FSDesignReplay','Position',[80 80 1160 740]);
uimenu(fig,'Text','Open design study','MenuSelectedFcn',@(~,~)fs_study_app());
layout=uigridlayout(fig,[6 2]);
layout.RowHeight={40,40,'2x','1x',36,26};
bar=uigridlayout(layout,[1 8]); bar.Layout.Column=[1 2];
bar.ColumnWidth={45,52,50,'1x',55,'1x',175,90};
uilabel(bar,'Text','Run slot');
slot=uidropdown(bar,'Items',{'A','B'},'ValueChangedFcn',@restoreSetup);
uilabel(bar,'Text','Profile');
profile=uidropdown(bar,'Items',cellstr(profiles.profile));
uilabel(bar,'Text','Scenario');
scenario=uidropdown(bar,'Items',cellstr(scenarios.name),'Value','Bump');
keys=["springF","springR","gearRatio","chainRatio","lsdVisc","lsdPre","lsdTBR"];
names={'Front spring (N/m)','Rear spring (N/m)','Reduction gear ratio','Chain ratio', ...
    'LSD viscous (N m s/rad)','LSD preload (N m)','LSD torque bias ratio'};
overrides=struct();
parameter=uidropdown(bar,'Items',names,'ItemsData',cellstr(keys),'ValueChangedFcn',@showParameter);
value=uieditfield(bar,'numeric','Value',defaults.springF,'Limits',[0 Inf], ...
    'ValueChangedFcn',@editParameter,'Tooltip','Provisional design parameter');
buttons=uigridlayout(layout,[1 9]); buttons.Layout.Column=[1 2];
buttons.ColumnWidth=[repmat({'1x'},1,8),{170}];
uibutton(buttons,'Text','Run Lite34','ButtonPushedFcn',@simulate);
uibutton(buttons,'Text','Load run','ButtonPushedFcn',@loadRun);
uibutton(buttons,'Text','Save run','ButtonPushedFcn',@saveRun);
uibutton(buttons,'Text','Load route CSV','ButtonPushedFcn',@loadRoute);
uibutton(buttons,'Text','Clear route','ButtonPushedFcn',@clearRoute);
camera=uidropdown(buttons,'Items',{'Follow','Overview'},'ValueChangedFcn',@frame);
player=uibutton(buttons,'state','Text','Play','ValueChangedFcn',@play);
inspector=uibutton(buttons,'Text','Open in SDI','Tag','OpenInSDI','Enable','off', ...
    'ButtonPushedFcn',@showInspector);
signal=uidropdown(buttons,'Tag','ReplaySignal','Items', ...
    {'FL load','FR load','RL load','RR load','Speed','Yaw rate','Pack power', ...
    'FL damper travel','Pack SOC','Pack terminal energy'}, ...
    'ValueChangedFcn',@(~,~)refresh());
scene=uiaxes(layout,'Tag','ReplayScene'); scene.Layout.Column=[1 2];
xlabel(scene,'X (m)'); ylabel(scene,'Y (m)'); zlabel(scene,'Z (m)');
loadAxes=uiaxes(layout,'Tag','ReplayValueAxes'); rollAxes=uiaxes(layout,'Tag','ReplayRollAxes');
slider=uislider(layout,'Limits',[0 1],'MinorTicks',[],'ValueChangedFcn',@frame);
slider.Layout.Column=[1 2];
status=uilabel(layout,'Text','Select A or B. Saved runs can be replayed without simulation.');
status.Layout.Column=[1 2];
runs=cell(1,2); configs=cell(1,2); route=[]; routeName=""; palette=lines(2);
inspectorIDs=nan(1,2);
artists=cell(1,2); cursors=gobjects(0);
for fileIndex=1:numel(files)
    openRun(files(fileIndex),fileIndex);
end
if ~isempty(files), refresh(); restoreSetup(); end
    function i=active()
        i=1+strcmp(slot.Value,'B');
    end
    function editParameter(~,~)
        overrides.(parameter.Value)=value.Value;
    end
    function showParameter(varargin)
        key=parameter.Value;
        if isfield(overrides,key), value.Value=overrides.(key); else, value.Value=defaults.(key); end
    end
    function restoreSetup(varargin)
        i=active();
        if isempty(configs{i}), return; end
        c=configs{i}; overrides=struct();
        for key=keys
            if c.p.(key)~=defaults.(key), overrides.(key)=c.p.(key); end
        end
        if any(strcmp(profile.Items,c.profile)), profile.Value=char(c.profile); end
        if any(strcmp(scenario.Items,c.scenario)), scenario.Value=char(c.scenario); end
        route=[]; routeName=""; scenario.Enable='on';
        if isfield(runs{i},'options') && isfield(runs{i}.options,'Route')
            route=runs{i}.options.Route; routeName="Saved course";
            if isfield(runs{i}.options,'RouteName'), routeName=runs{i}.options.RouteName; end
            scenario.Enable='off';
        end
        showParameter(); frame();
    end
    function simulate(~,~)
        i=active(); status.Text="Running "+string(slot.Value)+" ..."; drawnow;
        dialog=uiprogressdlg(fig,'Title','Lite34 simulation','Message','Preparing vehicle ...', ...
            'Cancelable','on');
        cleanup=onCleanup(@()delete(dialog));
        try
            options=struct('Parameters',overrides,'ProgressFcn',@updateProgress);
            initialScenario=scenario.Value;
            if ~isempty(route)
                options.Route=route;
                options.RouteName=routeName;
                initialScenario='Acceleration'; % Stationary launch, course driver supplies commands.
            end
            [runs{i},configs{i}]=fs_lite_run(profile.Value,initialScenario,options);
            inspectorIDs(i)=nan;
            refresh();
        catch problem
            status.Text=problem.message;
        end
        function updateProgress(fraction,simTime)
            if dialog.CancelRequested, error('FS:Cancelled','Simulation cancelled'); end
            dialog.Value=fraction; dialog.Message=sprintf('Simulated %.2f s',simTime);
            drawnow limitrate
        end
    end
    function loadRoute(~,~)
        [file,folder]=uigetfile('*.csv');
        if isequal(file,0), return; end
        try
            route=fsd.readCourse(fullfile(folder,file));
        catch problem
            status.Text=problem.message;
            return
        end
        routeName=string(file); scenario.Enable='off';
        status.Text="Route loaded: "+routeName+" | standing start";
    end
    function clearRoute(varargin)
        route=[]; routeName=""; scenario.Enable='on'; status.Text='Using scenario driver';
    end
    function loadRun(~,~)
        [file,folder]=uigetfile('*.mat');
        if isequal(file,0), return; end
        try
            openRun(fullfile(folder,file),active()); refresh(); restoreSetup();
        catch problem
            status.Text=problem.message;
        end
    end
    function openRun(file,i)
        data=load(file,'r','c');
        assert(isfield(data,'r') && isfield(data,'c') && ...
            all(isfield(data.r,{'states','time','vehicle','tires','battery','kinematics','suspension'})) && ...
            all(isfield(data.c,{'p','profile','scenario'})), 'Expected a vehicle replay MAT file with r and c.');
        r=data.r; t=r.time(:);
        native=isfield(r,'hubMotion');
        columns=20+4*double(native);
        assert(numel(t)>=2 && t(1)==0 && all(diff(t)>0) && all(isfinite(t)) && ...
            isequal(size(r.states),[numel(t) 34]) && isequal(size(r.tires),[numel(t) 24]) && ...
            size(r.vehicle,1)==numel(t) && size(r.vehicle,2)>=5 && ...
            size(r.battery,1)==numel(t) && size(r.battery,2)>=4 && ...
            isequal(size(r.kinematics),[numel(t) columns]) && isequal(size(r.suspension),[numel(t) 20]), ...
            'Invalid replay channels.');
        if native
            assert(all(isfield(r,{'chassisMotion','nativeWrench'})) && ...
                isequal(size(r.hubMotion),[numel(t) 72]) && ...
                isequal(size(r.chassisMotion),[numel(t) 18]) && isequal(size(r.nativeWrench),[numel(t) 24]), ...
                'Invalid native Multibody replay channels.');
        end
        runs{i}=r; configs{i}=data.c;
        inspectorIDs(i)=nan;
    end
    function saveRun(~,~)
        i=active(); if isempty(runs{i}), return; end
        [file,folder]=uiputfile('*.mat');
        if isequal(file,0), return; end
        r=runs{i}; c=configs{i}; save(fullfile(folder,file),'r','c');
    end
    function showInspector(~,~)
        try
            existing=Simulink.sdi.getAllRunIDs;
            for n=find(~cellfun(@isempty,runs))
                if ~ismember(inspectorIDs(n),existing)
                    inspectorIDs(n)=fs_sdi_run(runs{n},runLabel(n));
                end
            end
            if ~batchStartupOptionUsed, Simulink.sdi.view; end
        catch problem
            status.Text=problem.message;
        end
    end
    function label=runLabel(n)
        r=runs{n}; c=configs{n};
        maneuver=c.scenario;
        if isfield(r,'options') && isfield(r.options,'RouteName'), maneuver=r.options.RouteName; end
        label=sprintf('%c %s/%s %.0f N/m',64+n,c.profile,maneuver,c.p.springF);
        if isfield(r,'backend'), label=sprintf('%s (%s)',label,r.backend); end
    end
    function refresh()
        replayTime=slider.Value;
        delete(cursors);
        cla(loadAxes); cla(rollAxes); hold(loadAxes,'on'); hold(rollAxes,'on');
        cla(scene); hold(scene,'on'); axis(scene,'equal'); grid(scene,'on'); view(scene,3);
        stop=0; labels=strings(1,2);
        for n=find(~cellfun(@isempty,runs))
            r=runs{n}; stop=max(stop,r.time(end));
            label=runLabel(n);
            labels(n)=string(label);
            values=[r.tires(:,9:12),r.vehicle(:,1),r.vehicle(:,5),r.battery(:,4), ...
                1000*r.suspension(:,13),100*r.states(:,25),0.001*r.states(:,30)];
            column=strcmp(signal.Items,signal.Value);
            plot(loadAxes,r.time,values(:,column),'Color',palette(n,:),'DisplayName',label);
            plot(rollAxes,r.time,rad2deg(r.states(:,4)),'Color',palette(n,:),'DisplayName',label);
            plot3(scene,r.states(:,1),r.states(:,2),zeros(size(r.time)),'Color',palette(n,:));
            if isfield(r,'options') && isfield(r.options,'Route')
                path=r.options.Route; plot3(scene,path(:,2),path(:,3),zeros(size(path,1)),':k');
            end
            shape.body=patch(scene,nan(4,1),nan(4,1),nan(4,1),palette(n,:),'FaceAlpha',0.4);
            shape.rims=plot3(scene,nan,nan,nan,'Color',palette(n,:),'LineWidth',2);
            shape.force=quiver3(scene,zeros(4,1),zeros(4,1),zeros(4,1), ...
                zeros(4,1),zeros(4,1),zeros(4,1),0,'Color',palette(n,:),'Tag',"ReplayForces"+n);
            artists{n}=shape;
        end
        units={'N','N','N','N','m/s','rad/s','W','mm','%','kJ'};
        ylabel(loadAxes,string(signal.Value)+" ("+units{strcmp(signal.Items,signal.Value)}+")");
        ylabel(rollAxes,'Roll (deg)');
        xlabel(loadAxes,'Time (s)'); xlabel(rollAxes,'Time (s)'); legend(rollAxes,'show');
        cursors=[xline(loadAxes,0,'--','Tag','ReplayTime','HandleVisibility','off'), ...
            xline(rollAxes,0,'--','Tag','ReplayTime','HandleVisibility','off')];
        slider.Value=min(replayTime,stop); slider.Limits=[0 max(stop,eps)];
        description=strjoin(labels(labels~=""),"   |   ");
        if stop>0
            slider.MajorTicks=linspace(0,stop,6);
            inspector.Enable='on';
        end
        if all(~cellfun(@isempty,configs))
            for key=keys
                first=configs{1}.p.(key); second=configs{2}.p.(key);
                if first~=second
                    description=description+compose("   %s %.4g → %.4g",key,first,second);
                end
            end
        end
        status.Text=description;
        frame();
    end
    function frame(varargin)
        focus=[];
        for n=find(~cellfun(@isempty,runs))
            r=runs{n}; p=configs{n}.p;
            shape=artists{n};
            if slider.Value>r.time(end)
                set([shape.body shape.rims shape.force],'Visible','off');
                continue;
            end
            set([shape.body shape.rims shape.force],'Visible','on');
            [~,j]=min(abs(r.time-slider.Value));
            if isfield(r,'hubMotion')
                pose=fsd.nativeReplayPose(r,p,j);
            else
                pose=fsd.liteReplayPose(r,p,j);
            end
            set(shape.body,'XData',pose.body(:,1),'YData',pose.body(:,2),'ZData',pose.body(:,3));
            set(shape.rims,'XData',pose.rims(:,1),'YData',pose.rims(:,2),'ZData',pose.rims(:,3));
            set(shape.force,'XData',pose.contact(:,1),'YData',pose.contact(:,2),'ZData',pose.contact(:,3), ...
                'UData',pose.force(:,1)/1000,'VData',pose.force(:,2)/1000,'WData',pose.force(:,3)/1000);
            if isempty(focus) || n==active(), focus=pose.cg; end
        end
        if ~isempty(focus) && strcmp(camera.Value,'Follow')
            xlim(scene,focus(1)+[-3 3]); ylim(scene,focus(2)+[-3 3]); zlim(scene,[-0.5 2]);
        else
            axis(scene,'tight');
        end
        title(scene,sprintf('%.2f s   |   tire forces: 1 m per kN',slider.Value));
        set(cursors,'Value',slider.Value);
    end
    function play(~,~)
        if all(cellfun(@isempty,runs)), player.Value=false; return; end
        if ~player.Value, return; end
        if slider.Value>=slider.Limits(2), slider.Value=0; end
        start=slider.Value; timer=tic;
        while isvalid(fig) && player.Value && slider.Value<slider.Limits(2)
            slider.Value=min(slider.Limits(2),start+toc(timer)); frame(); drawnow;
        end
        if isvalid(fig), player.Value=false; end
    end
end
