function project = fs_design_project()
% Create/open the MATLAB Project and register the design app shortcut.
root=string(fileparts(mfilename('fullpath')));
project=matlab.project.rootProject;
if ~isempty(project)
    assert(string(project.RootFolder)==root,'Close the other MATLAB project first.');
elseif isempty(dir(fullfile(root,'*.prj')))
    project=matlab.project.createProject('Folder',root,'Name','FS EV Design');
else
    project=openProject(root);
end
folders=[root,fullfile(root,'kernels')];
for folder=folders
    if ~any(string({project.ProjectPath.File})==folder), addPath(project,folder); end
end
patterns=["*.m","+fsd/*.m","kernels/*.m","config/*.csv","config/events/*.json"];
registered=string({project.Files.Path});
for pattern=patterns
    files=dir(fullfile(root,pattern));
    for f=files.'
        file=fullfile(f.folder,f.name);
        if ~any(registered==file), addFile(project,file); end
    end
end
app=fullfile(root,'fs_design_app.m');
if ~any(string({project.Shortcuts.File})==app), addShortcut(project,app); end
end
