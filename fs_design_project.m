function project = fs_design_project()
% Create or open the portable MATLAB Project and its workbench shortcut.
root=string(fileparts(mfilename('fullpath')));
project=matlab.project.rootProject;
if ~isempty(project)
    assert(string(project.RootFolder)==root,'Close the other MATLAB project first.');
elseif isempty(dir(fullfile(root,'*.prj')))
    project=matlab.project.createProject('Folder',root,'Name','FS EV Design');
else
    project=openProject(root);
end
folders=[root,fullfile(root,'kernels'),fullfile(root,'models')];
for folder=folders
    if isfolder(folder) && ~any(string({project.ProjectPath.File})==folder), addPath(project,folder); end
end
patterns=["*.m","+fsd/*.m","kernels/*.m","config/**/*.csv","config/**/*.json", ...
    "models/*.slx","examples/**/*.mat","examples/**/*.csv","examples/**/*.json", ...
    "docs/DELIVERY_PLAN.md","docs/QUICK_START.md","THIRD_PARTY_NOTICES.md"];
registered=string({project.Files.Path});
for pattern=patterns
    files=dir(fullfile(root,pattern));
    for f=files.'
        file=fullfile(f.folder,f.name);
        if ~any(registered==file), addFile(project,file); end
    end
end
for shortcut=["fs_workbench.m","fs_design_app.m"]
    app=fullfile(root,shortcut);
    if isfile(app) && ~any(string({project.Shortcuts.File})==app), addShortcut(project,app); end
end
end
