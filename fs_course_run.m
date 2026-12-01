function [r,c]=fs_course_run(routeFile,folder,opts)
% Run a closed-loop course and export inputs to the independent scorer.
arguments
    routeFile (1,1) string
    folder (1,1) string
    opts.Profile (1,1) string = ""
    opts.Parameters (1,1) struct = struct()
    opts.Duration (1,1) double = NaN
    opts.Backend (1,1) string {mustBeMember(opts.Backend,["Lite","Simulink","Full"])} = "Lite"
end
route=fsd.readCourse(routeFile);
[~,name]=fileparts(routeFile);
options=struct('Route',route,'RouteName',name,'Parameters',opts.Parameters);
folder=fsd.outputFolder(folder);
profile=opts.Profile;
if profile==""
    profile="Baseline";
    if opts.Backend=="Full", profile="Detailed"; end
end
switch opts.Backend
    case "Lite"
        if ~isnan(opts.Duration), options.Duration=opts.Duration; end
        [r,c]=fs_lite_run(profile,"Acceleration",options);
    case "Simulink"
        [r,c]=fs_run(profile,"Acceleration",NaN,Route=route,Folder=folder, ...
            Parameters=opts.Parameters,Duration=opts.Duration);
    case "Full"
        assert(strcmpi(profile,"Detailed"),'The Full course backend uses the Detailed profile.');
        model=fs_build_detailed(folder,"Full",Route=route,Parameters=opts.Parameters,Duration=opts.Duration);
        cleanupCourse=onCleanup(@()close_system(model,0));
        [r,c]=fsd.simulate(model,"Acceleration",Duration=opts.Duration);
end
options.Duration=r.time(end);
r.options=options;
r.backend=opts.Backend;
r.source=struct('revision',getenv('GITHUB_SHA'),'routeName',name);
fs_event_trace(r,fullfile(folder,"trace.csv"),c);
replay=struct('r',r,'c',c);
if opts.Backend=="Full"
    replay.r=fsd.sampleReplay(r,0.010);
end
save(fullfile(folder,"replay.mat"),'-struct','replay','-v7');
end
