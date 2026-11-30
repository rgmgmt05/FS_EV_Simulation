function report = fs_validation_suite()
% Run every presently implemented test family, including the native rigs.
% Does NOT certify vehicle-vs-real-world accuracy or main-model native coupling.
root=fileparts(mfilename('fullpath'));
folder=fullfile(root,'results');
if ~isfolder(folder), mkdir(folder); end
names=["Vehicle integration and software checks"; ...
       "Native drivetrain mechanical bench"; ...
       "Native front/rear Multibody K&C rigs"];
status=repmat("NOT_RUN",3,1);
details=repmat("",3,1);
elapsed=zeros(3,1);
report=struct;

for i=1:3
    timer=tic;
    fprintf('[VALIDATION] START %s\n',names(i));
    try
        switch i
            case 1
                report.vehicle=fs_project();
                assert(all(report.vehicle.tests.Status=="PASS"), ...
                    'Some main-vehicle test groups failed.');
            case 2
                report.driveline=fs_driveline();
                assert(height(report.driveline)==2, ...
                    'Expected open-differential and clutch-LSD tests.');
            case 3
                report.multibody=fs_multibody();
                assert(height(report.multibody)==106, ...
                    'Expected 53 front + 53 rear native kinematic points.');
        end
        status(i)="PASS";
    catch exception
        status(i)="FAIL";
        details(i)=string(getReport(exception,'extended','hyperlinks','off'));
    end
    elapsed(i)=toc(timer);
    fprintf('[VALIDATION] %s %s (%.1f s)\n',status(i),names(i),elapsed(i));
end

summary=table(names,status,elapsed,details, ...
    'VariableNames',{'Suite','Status','Elapsed_s','Detail'});
report.summary=summary;
writetable(summary,fullfile(folder,'validation-suite.csv'));

fid=fopen(fullfile(folder,'validation-suite.md'),'w','n','UTF-8');
assert(fid>=0,'Cannot write validation-suite.md.');
cleanup=onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'# FS EV validation suite\n\n');
fprintf(fid,'Generated %s; MATLAB %s.\n\n', ...
    char(datetime('now','Format','yyyy-MM-dd HH:mm:ss')),version);
fprintf(fid,'| Suite | Status | Elapsed (s) |\n|---|---|---:|\n');
for i=1:3
    fprintf(fid,'| %s | %s | %.1f |\n',names(i),status(i),elapsed(i));
end
fprintf(fid,'\n**Scope:** Software execution and scripted consistency tests. ');
fprintf(fid,['The native Driveline and Multibody rigs are independent from the ' ...
    'main 34-state MATLAB Function-based vehicle model.\n']);
fprintf(fid,['**Open validation gates:** dynamic native-component vehicle integration; ' ...
    'independent mechanical energy/momentum residuals; measured vehicle, tire, ' ...
    'suspension, motor and battery data; event-course accuracy.\n']);
for i=1:3
    if status(i)=="FAIL"
        fprintf(fid,'\n## %s: FAILED\n\n~~~\n%s\n~~~\n', ...
            names(i),details(i));
    end
end
assert(all(status=="PASS"), ...
    'The full validation suite has failures; see results/validation-suite.md.');
end
