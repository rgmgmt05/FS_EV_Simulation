function verify_delivery_windows(output)
% Exercise the real Windows watchdog with a minimal licensed MATLAB child.
assert(ispc,'The Windows process tree test requires a Windows runner.');
output=fsd.outputFolder(output);
matlab=fullfile(matlabroot,'bin','matlab.exe');
try
    transcript=fsd.pythonTool("gate_b.py",["--suite";"b2-startup";"--matlab";string(matlab); ...
        "--timeout-sec";"120";"--memory-mib";"2048";"--isolated-prefs"]);
    writelines(string(transcript),fullfile(output,'windows-guard.txt'));
catch problem
    stderr=dir(fullfile(fileparts(fileparts(mfilename('fullpath'))),'results','session-gate-b','*','stderr.log'));
    if ~isempty(stderr)
        [~,newest]=max([stderr.datenum]);
        message=lower(fileread(fullfile(stderr(newest).folder,stderr(newest).name)));
        patterns=["file system inconsistency","license checkout failed","licensing error", ...
            "license manager error","license file","unable to launch","unable to access", ...
            "access is denied","initialization failed","fatal startup error"];
        present=patterns(arrayfun(@(pattern)contains(message,pattern),patterns));
        writelines(["bytes="+strlength(string(message));present(:)],fullfile(output,'startup-classification.txt'));
        fprintf('Windows child stderr classifications: %s\n',strjoin(present,", "));
    end
    rethrow(problem);
end
end
