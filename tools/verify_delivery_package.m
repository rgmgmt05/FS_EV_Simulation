function verify_delivery_package(package,output)
% Verify the extracted project in a clean MATLAB path and writable location.
originalFolder=pwd;
originalPath=path;
cleanup=onCleanup(@()restore(originalFolder,originalPath));
restoredefaultpath;
cd(package);
proj=openProject(package);
closeProject=onCleanup(@()close(proj));
root=string(proj.RootFolder);
resolved=string(which('fs_workbench'));
assert(resolved==fullfile(root,'fs_workbench.m'),'The workbench resolved outside the package.');
assert(any(string({proj.Shortcuts.File})==resolved),'Project shortcut is missing.');
names=["FS_EV","FS_EV_Detailed","FS_EV_Detailed_Full"];
for name=names
    model=fullfile(root,'models',name+".slx");
    info=Simulink.MDLInfo(model);
    assert(string(info.BlockDiagramName)==name,'Missing or invalid delivered diagram %s.',name);
    assert(any(string({proj.Files.Path})==model),'Diagram was not registered with the project.');
end
checks=runChecks(proj);
output=fsd.outputFolder(output);
report=struct('matlab',version,'diagrams',names, ...
    'project_check_ids',{string({checks.ID})},'project_check_pass',{[checks.Passed]});
writelines(jsonencode(report,PrettyPrint=true),fullfile(output,'project-checks.json'));
assert(all([checks.Passed]),'A delivered MATLAB Project check failed.');
updateDependencies(proj);
[r,c]=fs_run("Baseline","Acceleration");
metrics=fs_metrics(r,c);
assert(metrics.Acceleration75m_s>4.5 && metrics.Acceleration75m_s<6);
close_system('FS_EV',0);
addpath(fullfile(root,'tools'));
verify_delivery_workbench(output,"package");
study=fs_study_app(fullfile(root,'examples','design-study'));
closeStudy=onCleanup(@()delete(study));
results=findall(study,'Tag','StudyResults');
assert(height(results.Data)==2 && all(results.Data.Feasible));
writelines("PASS extracted project, three diagrams, standalone reduced run, live event and replay", ...
    fullfile(output,'acceptance.txt'));
end

function restore(folder,searchPath)
cd(folder);
path(searchPath);
end
