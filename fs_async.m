% Run the documented entry point and leave a status file for long-running MCP sessions.
folder=fullfile(fileparts(mfilename('fullpath')),'results');
statusFile=fullfile(folder,'async-status.txt');
file=fopen(statusFile,'w','n','UTF-8'); fprintf(file,'RUNNING\n'); fclose(file);
try
    fs_environment();
    fs_project();
    message='PASS';
catch exception
    message=sprintf('FAIL\n%s',getReport(exception,'extended','hyperlinks','off'));
end
file=fopen(statusFile,'w','n','UTF-8'); fprintf(file,'%s\n',message); fclose(file);
