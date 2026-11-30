function report = fs_project()
% One entry point for regeneration, simulations, automated tests and results.
root=fileparts(mfilename('fullpath'));
result=fullfile(root,'results');
if ~isfolder(result), mkdir(result); end
logFile=fullfile(result,'run.log');
worked=tic;
logLine(logFile,'START','R'+string(version('-release'))+" "+string(version));
profiles=["Baseline","Detailed","Comparison"];
scenarios=readtable(fullfile(root,'config','scenarios.csv'),'TextType','string');
tests=table('Size',[0 5],'VariableTypes',{'string','string','string','string','string'}, ...
    'VariableNames',{'Profile','Scenario','Test','Status','Detail'});
metrics=table;
fs_build(profiles(1));
logLine(logFile,'BUILD',"models/FS_EV.slx");
c=fs_config;
knc=array2table(c.knc,'VariableNames',{'bump_m','front_camber_rad','front_toe_rad', ...
    'front_stroke_m','front_motion_ratio','rear_camber_rad','rear_toe_rad','rear_stroke_m','rear_motion_ratio'});
writetable(knc,fullfile(result,'knc.csv'));
tests=check(tests,logFile,"All","All","structure",@() fs_verify("structure",[],c));
tests=check(tests,logFile,"All","All","mechanisms",@() fs_verify("mechanisms",[],c));
tests=check(tests,logFile,"All","All","competition metric definitions",@() fs_test_metrics());
for i=1:numel(profiles)
    data=struct;
    lastConfig=[];
    for j=1:height(scenarios)
        scenario=scenarios.name(j);
        start=tic;
        logLine(logFile,'SIM START',profiles(i)+" / "+scenario);
        try
            [r,c]=fs_run(profiles(i),scenario);
            lastConfig=c;
            logLine(logFile,'SIM DONE',compose('%s / %s / %.2fs',profiles(i),scenario,toc(start)));
            tests=add(tests,profiles(i),scenario,"compile and simulate","PASS","");
        catch ex
            logLine(logFile,'SIM FAIL',string(getReport(ex,'extended','hyperlinks','off')));
            tests=add(tests,profiles(i),scenario,"compile and simulate","FAIL",string(ex.message));
            continue;
        end
        tests=check(tests,logFile,profiles(i),scenario,"finite, wiring and energy",@() fs_verify("signals",r,c));
        tests=check(tests,logFile,profiles(i),scenario,"maneuver acceptance",@() fs_verify("maneuver",r,c));
        data.(char(scenario))=r;
        row=fs_metrics(r,c);
        if isempty(metrics), metrics=row; else, metrics=[metrics;row]; end %#ok<AGROW>
    end
    if ~isempty(lastConfig)
        save(fullfile(result,profiles(i)+".mat"),'data','lastConfig');
        tests=check(tests,logFile,profiles(i),"All","plots",@() fs_plot(data,knc,profiles(i),result));
    end
    writetable(tests,fullfile(result,'tests.csv'));
    if ~isempty(metrics), writetable(metrics,fullfile(result,'metrics.csv')); end
end
for profile=profiles
    tests=check(tests,logFile,profile,"Acceleration","step convergence",@() convergence(result,profile));
end
writetable(tests,fullfile(result,'tests.csv'));
writeReport(result,tests,metrics,toc(worked));
logLine(logFile,'END',compose('%d passed / %d failed / %.1f s', ...
    nnz(tests.Status=="PASS"),nnz(tests.Status=="FAIL"),toc(worked)));
report=struct('tests',tests,'metrics',metrics,'directory',result);
assert(all(tests.Status=="PASS"),'%d test groups failed. See results/tests.csv.',nnz(tests.Status=="FAIL"));
end

function convergence(result,profile)
previous=load(fullfile(result,profile+".mat"),'data');
coarse=previous.data.Acceleration;
cfg=fs_config(profile,"Acceleration");
fine=fs_run(profile,"Acceleration",cfg.step/2);
assert(abs(coarse.vehicle(end,1)-fine.vehicle(end,1))<0.20 && ...
    abs(coarse.states(end,25)-fine.states(end,25))<5e-4,'Step sensitivity exceeded tolerance.');
end

function t=check(t,file,profile,scenario,label,test)
try
    test();
    t=add(t,profile,scenario,label,"PASS","");
    logLine(file,'PASS',profile+" / "+scenario+" / "+label);
catch ex
    t=add(t,profile,scenario,label,"FAIL",string(ex.message));
    logLine(file,'FAIL',profile+" / "+scenario+" / "+label+newline+ ...
        string(getReport(ex,'extended','hyperlinks','off')));
end
end

function t=add(t,profile,scenario,test,status,detail)
t(end+1,:)={profile,scenario,test,status,detail};
end

function logLine(file,status,message)
record=sprintf('[%s] %s %s',string(datetime('now','Format','yyyy-MM-dd HH:mm:ss')),string(status),string(message));
disp(record);
fid=fopen(file,'a','n','UTF-8');
assert(fid>=0,'Cannot open the run log.');
cleanup=onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s\n',record);
end

function writeReport(root,t,m,elapsed)
fid=fopen(fullfile(root,'verification.md'),'w','n','UTF-8');
assert(fid>=0,'Cannot open the report.');
cleanup=onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'# FS EV verification\n\n');
fprintf(fid,'MATLAB %s. %d groups passed, %d failed. Elapsed %.1f s.\n\n', ...
    version,nnz(t.Status=="PASS"),nnz(t.Status=="FAIL"),elapsed);
fprintf(fid,'Input data are provisional. See tests.csv, metrics.csv, and the MAT files.\n\n');
fprintf(fid,'| Profile | Completed simulations | Maneuvers passed |\n|---|---:|---:|\n');
for profile=["Baseline","Detailed","Comparison"]
    success=t.Profile==profile & t.Status=="PASS";
    fprintf(fid,'| %s | %d | %d |\n',profile,nnz(success & t.Test=="compile and simulate"), ...
        nnz(success & t.Test=="maneuver acceptance"));
end
failure=t(t.Status=="FAIL",:);
for i=1:height(failure)
    fprintf(fid,'\n- %s / %s / %s: %s\n',failure.Profile(i), ...
        failure.Scenario(i),failure.Test(i),replace(failure.Detail(i),newline,' '));
end
if ~isempty(m)
    fprintf(fid,'\n| Profile | Scenario | Peak speed km/h | Peak longitudinal g | Min longitudinal g | Final SOC %% |\n');
    fprintf(fid,'|---|---|---:|---:|---:|---:|\n');
    for i=1:height(m)
        fprintf(fid,'| %s | %s | %.2f | %.2f | %.2f | %.2f |\n',m.Profile(i),m.Scenario(i), ...
            m.PeakSpeed_kmh(i),m.PeakAx_g(i),m.MinAx_g(i),100*m.FinalSOC(i));
    end
end
end
