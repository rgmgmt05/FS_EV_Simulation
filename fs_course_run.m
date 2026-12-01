function [r,c]=fs_course_run(routeFile,folder,opts)
% Run a closed-loop Lite course and export inputs to the independent scorer.
arguments
    routeFile (1,1) string
    folder (1,1) string
    opts.Profile (1,1) string = "Baseline"
    opts.Parameters (1,1) struct = struct()
    opts.Duration (1,1) double = NaN
end
route=fsd.readCourse(routeFile);
[~,name]=fileparts(routeFile);
options=struct('Route',route,'RouteName',name,'Parameters',opts.Parameters);
if ~isnan(opts.Duration), options.Duration=opts.Duration; end
[r,c]=fs_lite_run(opts.Profile,"Acceleration",options);
r.source=struct('revision',getenv('GITHUB_SHA'),'routeName',name);
if ~isfolder(folder), mkdir(folder); end
fs_event_trace(r,fullfile(folder,"trace.csv"),c);
save(fullfile(folder,"replay.mat"),'r','c','-v7');
end
