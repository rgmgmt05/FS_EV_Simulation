function score=scoreTrace(traceFile,eventFile,scoreFile)
% Run the independent scorer with literal paths on Windows and Linux.
python="python3";
if ispc, python="python"; end
root=fileparts(fileparts(mfilename('fullpath')));
script=fullfile(root,'tools','score_events.py');
launcher="import os,runpy,sys; p=os.environ; "+ ...
    "sys.argv=[p['FS_EV_SCORE_SCRIPT'],p['FS_EV_SCORE_TRACE'],p['FS_EV_SCORE_EVENT']]; "+ ...
    "runpy.run_path(sys.argv[0],run_name='__main__')";
command=python+" -B -c "+char(34)+launcher+char(34);
[code,output]=system(command,'FS_EV_SCORE_SCRIPT',script, ...
    'FS_EV_SCORE_TRACE',traceFile,'FS_EV_SCORE_EVENT',eventFile);
assert(code==0,'Independent course scorer failed (exit %d): %s',code,output);
score=jsondecode(output);
writelines(string(output),scoreFile);
end
