function probe_gate_b2_sensor_ports
% Read-only diagnostic of the exact R2025b physical port and mask contracts.
% Generates only a temporary isolated model and never changes the baseline.
model = 'FS_GateB2_Port_Probe';
load_system('sm_lib');
if bdIsLoaded(model), close_system(model,0); end
new_system(model);
cleanup = onCleanup(@() cleanupModel(model));
outputFolder=fullfile(fileparts(fileparts(mfilename('fullpath'))),'results');
if ~isfolder(outputFolder), mkdir(outputFolder); end
outputFile=fullfile(outputFolder,'gate-b2-port-probe.txt');
diary(outputFile);
diaryCleanup=onCleanup(@() diary('off'));
fprintf('Diagnostic file: %s\n',outputFile);
fprintf('MATLAB release: %s / %s\n',version('-release'),version);
src = 'sm_lib/Frames and Transforms/Transform Sensor';
variants = ["Default","SenseZ","SenseXYZ","SenseXYZDot","SenseR","SenseOmega","SenseDist","SenseDistDot"];
for i = 1:numel(variants)
    tag = variants(i);
    block = model + "/" + tag;
    fprintf('\n=== %s ===\n',tag);
    try
        add_block(src,block,'Position',[100 50+75*i 280 88+75*i]);
        if tag~="Default"
            set_param(block,char(tag),'on');
        end
        fprintf('Current sensed mask option: %s\n',tag);
        pp = simscape.connectionPortProperties(block);
        fprintf('Physical ports (%d):\n',numel(pp));
        for j = 1:numel(pp)
            fprintf('  Name=%s Label=%s\n', ...
                char(string(pp(j).Name)),char(string(pp(j).Label)));
        end
        names = string(get_param(block,'MaskNames'));
        vals = string(get_param(block,'MaskValues'));
        idx = contains(names,'Sense','IgnoreCase',true) | ...
              contains(names,'Translation','IgnoreCase',true) | ...
              contains(names,'MeasurementFrame','IgnoreCase',true);
        fprintf('Selected mask values:\n');
        for j = find(idx(:)).'
            fprintf('  %s = %s\n',names(j),vals(j));
        end
        handles = get_param(block,'PortHandles');
        fprintf('Port handle groups:');
        groups = fieldnames(handles);
        for j = 1:numel(groups)
            fprintf(' %s:%d',groups{j},numel(handles.(groups{j})));
        end
        fprintf('\n');
    catch exc
        fprintf('PROBE ERROR: %s\n',getReport(exc,'basic','hyperlinks','off'));
    end
end
fprintf('\nProbe complete (model closed without saving).\n');
end

function cleanupModel(model)
if bdIsLoaded(model)
    close_system(model,0);
end
end
