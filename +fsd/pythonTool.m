function output=pythonTool(script,args)
% Pass literal paths and arguments to a repository Python tool.
python="python3";
if ispc, python="python"; end
root=fileparts(fileparts(mfilename('fullpath')));
script=fullfile(root,'tools',script);
launcher="import json,os,runpy,sys; p=os.environ; "+ ...
    "sys.argv=[p['FS_EV_TOOL_SCRIPT'],*json.loads(p['FS_EV_TOOL_ARGS'])]; "+ ...
    "sys.path.insert(0,os.path.dirname(sys.argv[0])); "+ ...
    "runpy.run_path(sys.argv[0],run_name='__main__')";
command=python+" -B -c "+char(34)+launcher+char(34);
[code,output]=system(command,'FS_EV_TOOL_SCRIPT',script,'FS_EV_TOOL_ARGS',jsonencode(string(args(:))));
assert(code==0,'Python tool failed (exit %d): %s',code,output);
end
