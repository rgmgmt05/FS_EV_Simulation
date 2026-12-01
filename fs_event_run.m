function score=fs_event_run(event,folder,opts)
% Run and independently score a competition event, with portable replay output.
arguments
    event (1,1) string {mustBeMember(event,["acceleration","skidpad","autocross","endurance"])}
    folder (1,1) string
    opts.Profile (1,1) string = "Baseline"
    opts.Backend (1,1) string {mustBeMember(opts.Backend,["Lite","Simulink","Full"])} = "Lite"
    opts.Parameters (1,1) struct = struct()
    opts.CourseFile (1,1) string = ""
    opts.RouteFile (1,1) string = ""
end
folder=fsd.outputFolder(folder);
entries=dir(folder);
assert(isempty(setdiff(string({entries.name}),["." ".."])),'Use an empty results folder for each event.');
if opts.Backend=="Full"
    assert(strcmpi(opts.Profile,"Detailed") && ...
        all(ismember(string(fieldnames(opts.Parameters)),["springF","springR","chainRatio","gearRatio"])), ...
        'Full uses Detailed, with tunable spring rates and reduction ratios.');
end
if opts.CourseFile==""
    assert(opts.RouteFile=="",'Supply event JSON for an external route.');
    [eventFile,routeFile]=fsd.prepareEvent(event,folder);
else
    definition=jsondecode(fileread(opts.CourseFile));
    assert(string(definition.event)==event,'Event JSON does not match the selection.');
    eventFile=fullfile(folder,"event.json");
    copyfile(opts.CourseFile,eventFile);
    routeFile="";
    if event=="acceleration"
        assert(opts.RouteFile=="",'Acceleration uses its standing-start maneuver.');
    else
        fsd.readCourse(opts.RouteFile);
        routeFile=fullfile(folder,"route.csv");
        copyfile(opts.RouteFile,routeFile);
    end
end
if event=="acceleration"
    switch opts.Backend
        case "Lite"
            [r,c]=fs_lite_run(opts.Profile,"Acceleration",struct('Parameters',opts.Parameters));
        case "Simulink"
            [r,c]=fs_run(opts.Profile,"Acceleration",NaN,Parameters=opts.Parameters);
        case "Full"
            assert(strcmpi(opts.Profile,"Detailed"),'The Full backend uses Detailed.');
            model=fs_build_detailed(folder,"Full",Parameters=opts.Parameters);
            cleanup=onCleanup(@()close_system(model,0));
            [r,c]=fsd.simulate(model,"Acceleration");
    end
    r.backend=opts.Backend;
    fs_event_trace(r,fullfile(folder,"trace.csv"),c);
    if opts.Backend=="Full", r=fsd.sampleReplay(r,0.010); end
    save(fullfile(folder,"replay.mat"),'r','c','-v7');
else
    [~,~]=fs_course_run(routeFile,folder,Profile=opts.Profile,Backend=opts.Backend,Parameters=opts.Parameters);
end
score=fsd.scoreTrace(fullfile(folder,"trace.csv"),eventFile,fullfile(folder,"score.json"));
end
