function fs_environment()
root=fileparts(mfilename('fullpath'));
fid=fopen(fullfile(root,'results','environment.txt'),'w','n','UTF-8');
assert(fid>=0);
cleanup=onCleanup(@() fclose(fid)); %#ok<NASGU>
fprintf(fid,'MATLAB %s\nRelease %s\nRoot %s\nExecutable %s\nPlatform %s\nPID %d\n', ...
    version,version('-release'),matlabroot,fullfile(matlabroot,'bin','matlab.exe'),computer,feature('getpid'));
features={'SIMULINK','Simscape','SimMechanics','SimDriveline','Power_System_Blocks', ...
    'Vehicle_Dynamics_Blockset','Simscape_Battery','Stateflow','Simulink_Test'};
for i=1:numel(features)
    featureName=features{i};
    [ok,message]=license('checkout',featureName);
    fprintf(fid,'%s available=%d checkout=%d %s\n',featureName,license('test',featureName),ok,message);
end
fprintf(fid,'\nSATK configuration: %s\n',which('satk.Configuration'));
if exist('library.settingsLookup','file') || ~isempty(which('library.settingsLookup'))
    fprintf(fid,'%s',evalc('disp(library.settingsLookup())'));
end
fprintf(fid,'\nInstalled products (ver):\n');
p=ver;
for i=1:numel(p)
    fprintf(fid,'%s | %s | %s\n',p(i).Name,p(i).Version,p(i).Release);
end
end
