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
if full
    includes=[source includes];
    source=fullfile(folder,"fullCourseDriver.m");
end
fsd.chart(model,name,source,c,[218 63],includes);
fsd.line(model,stateSignal,"Course_Plant_Sample/1");
fsd.line(model,"Course_Plant_Sample/1",name+"/1");
fsd.line(model,"Course_Cursor/1",name+"/2");
fsd.line(model,"Course_Route/1",name+"/3");
fsd.line(model,parametersSignal,name+"/4");
fsd.line(model,name+"/2","Course_Cursor/1");
end
