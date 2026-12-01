function addCourseDriver(model,name,stateSignal,parametersSignal,c,route,full)
% Use standard sampled blocks for the route state and continuous plant input.
folder=fullfile(c.root,"+fsd");
add_block("simulink/Sources/Constant",model+"/Course_Route", ...
    'Value','CourseRoute','Position',[45 65 144 92]);
assignin(get_param(model,'ModelWorkspace'),'CourseRoute',route);
add_block("simulink/Discrete/Zero-Order Hold",model+"/Course_Plant_Sample", ...
    'SampleTime','0.02','Position',[103 115 151 141]);
add_block("simulink/Discrete/Unit Delay",model+"/Course_Cursor", ...
    'SampleTime','0.02','InitialCondition','0','Position',[103 159 151 185]);
source=fullfile(folder,"courseDriver.m");
includes=fullfile(folder,"courseCommand.m");
commandWidth=14;
if full
    includes=[source includes];
    source=fullfile(folder,"fullCourseDriver.m");
    commandWidth=18;
end
path=fsd.chart(model,name,source,c,[218 63],includes);
chart=find(sfroot,'-isa','Stateflow.EMChart','Path',char(path));
% Fix the interface dimensions before Simulink resolves the feedback loop.
symbols=["x","prior","route","p","command","progress"];
sizes=["34","1",string(mat2str(size(route))),string(numel(c.parameters.value)),string(commandWidth),"1"];
for i=1:numel(symbols)
    data=find(chart,'-isa','Stateflow.Data','Name',char(symbols(i)));
    data.Props.Array.Size=char(sizes(i));
end
fsd.line(model,stateSignal,"Course_Plant_Sample/1");
sample="Course_Plant_Sample/1";
if full
    % Separate the native physical loop from the discrete controller by one tick.
    assignin(get_param(model,'ModelWorkspace'),'CourseInitialState',c.initial);
    add_block("simulink/Discrete/Unit Delay",model+"/Course_Sensor_Delay", ...
        'SampleTime','0.02','InitialCondition','CourseInitialState','Position',[164 115 202 141]);
    fsd.line(model,sample,"Course_Sensor_Delay/1");
    sample="Course_Sensor_Delay/1";
end
fsd.line(model,sample,name+"/1");
fsd.line(model,"Course_Cursor/1",name+"/2");
fsd.line(model,"Course_Route/1",name+"/3");
fsd.line(model,parametersSignal,name+"/4");
fsd.line(model,name+"/2","Course_Cursor/1");
end
