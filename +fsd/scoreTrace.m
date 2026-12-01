function score=scoreTrace(traceFile,eventFile,scoreFile)
% Run the independent scorer with literal paths on Windows and Linux.
output=fsd.pythonTool("score_events.py",[string(traceFile);string(eventFile)]);
score=jsondecode(output);
writelines(string(output),scoreFile);
end
