function verify_gate_b2_build(folder)
% Keep the generated model and record model-generation and compile outcomes.
if ~isfolder(folder), mkdir(folder); end
logFile=fullfile(folder,'build-and-compile.log');
model="FS_EV_Detailed_Full";
assert(~bdIsLoaded(model),'Close the existing %s model before this isolated test.',model);
cleanup=onCleanup(@() closeGenerated(model)); %#ok<NASGU>
record("START","Generate Full");
try
    [model,graph]=fs_build_detailed(folder,"Full");
    assert(strcmp(get_param(model,'SimMechanicsOpenEditorOnUpdate'),'off'), ...
        'Full model would open Multibody Explorer during the guarded update.');
    writetable(graph,fullfile(folder,'physical-ports.csv'));
    writetable(fsd.inventory(model,"Full"),fullfile(folder,'block-inventory.csv'));
    record("PASS","Generate Full","SimMechanicsOpenEditorOnUpdate=off");
catch problem
    record("FAIL","Generate Full",string(getReport(problem,'extended','hyperlinks','off')));
    rethrow(problem)
end
record("START","Compile Full");
try
    set_param(model,'SimulationCommand','update');
    record("PASS","Compile Full");
catch problem
    record("FAIL","Compile Full",string(getReport(problem,'extended','hyperlinks','off')));
    rethrow(problem)
end

    function record(status,stage,detail)
        if nargin<3, detail=""; end
        timestamp=datetime('now','TimeZone','UTC','Format','yyyy-MM-dd HH:mm:ss.SSS Z');
        line=compose("[%s] %s %s %s",string(timestamp),status,stage,detail);
        writelines(line,logFile,'WriteMode','append');
        fprintf('%s\n',line);
    end
end

function closeGenerated(model)
if bdIsLoaded(model)
    close_system(model,0);
end
end
