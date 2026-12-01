function [eventFile,routeFile]=prepareEvent(event,folder)
% Write reproducible built-in competition examples from project-authored inputs.
root=fileparts(fileparts(mfilename('fullpath')));
config=fullfile(root,'config','events');
eventFile=fullfile(folder,'event.json');
routeFile="";
switch event
    case "acceleration"
        copyfile(fullfile(config,'acceleration.json'),eventFile);
        return
    case "skidpad"
        copyfile(fullfile(config,'skidpad.json'),eventFile);
        speed="4.5";
    otherwise
        definition=jsondecode(fileread(fullfile(config,'autocross-synthetic.json')));
        if event=="endurance"
            definition.event='endurance';
            definition.laps=2;
            definition.limits=jsondecode(fileread(fullfile(config,'ase-endurance-limits.json')));
            definition.limits.energy_max_j=100000;
        end
        writelines(jsonencode(definition,PrettyPrint=true),eventFile);
        speed="6";
end
routeFile=fullfile(folder,'route.csv');
fsd.pythonTool("course_route.py",[eventFile;routeFile;"--speed-mps";speed]);
end
