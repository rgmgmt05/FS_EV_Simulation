function verify_delivery_windows(output)
% Exercise the real Windows watchdog with a minimal licensed MATLAB child.
assert(ispc,'The Windows process tree test requires a Windows runner.');
output=fsd.outputFolder(output);
matlab=fullfile(matlabroot,'bin','matlab.exe');
transcript=fsd.pythonTool("gate_b.py",["--suite";"b2-startup";"--matlab";string(matlab); ...
    "--timeout-sec";"120";"--memory-mib";"2048"]);
writelines(string(transcript),fullfile(output,'windows-guard.txt'));
end
