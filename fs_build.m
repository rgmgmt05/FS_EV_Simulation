function model = fs_build(profile,opts)
% Rebuild the complete standalone SLX from the pure MATLAB kernel sources.
arguments
    profile = "Baseline"
    opts.Folder (1,1) string = ""
    opts.Route (:,4) double = zeros(0,4)
    opts.Duration (1,1) double = NaN
end
c=fs_config(profile,"Acceleration");
model='FS_EV';
onCourse=~isempty(opts.Route);
folder=opts.Folder;
if folder=="", folder=fullfile(c.root,'models'); end
if onCourse
    model='FS_EV_Course';
    c=fsd.courseScenario(c,opts.Route,opts.Duration);
end
folder=fsd.outputFolder(folder);
file=fullfile(folder,[model '.slx']);
if bdIsLoaded(model)
    current=get_param(model,'FileName');
    assert(isempty(current) || strcmpi(current,file),'A different FS_EV model is open.');
    assert(strcmp(get_param(model,'Dirty'),'off'),'Save or discard unsaved FS_EV edits before rebuilding.');
    close_system(model,0);
end
versionDate=char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
fprintf('[%s] Build %s profile=%s\n',versionDate,model,c.profile);
new_system(model);
load_system('simulink');
ws=get_param(model,'ModelWorkspace');
assignin(ws,'P',c.parameters.value);
assignin(ws,'ParameterNames',c.parameters.name);
assignin(ws,'Cfg',c.variant);
assignin(ws,'Scenario',c.scenarioID);
assignin(ws,'X0',c.initial);
assignin(ws,'KNC',c.knc);
assignin(ws,'TireMap',c.tireMap);
assignin(ws,'MotorMap',c.motorMap);

constant(model,'Parameters','P',[30 35]);
constant(model,'Profile','Cfg',[30 90]);
if ~onCourse, constant(model,'Scenario','Scenario',[30 145]); end
constant(model,'Kinematics_Table','KNC',[30 200]);
constant(model,'Tire_Table','TireMap',[30 255]);
constant(model,'Motor_Table','MotorMap',[30 310]);
if ~onCourse
    add_block('simulink/Sources/Clock',[model '/Clock'],'Position',[45 360 65 380]);
end
add_block('simulink/Continuous/Integrator',[model '/Vehicle_State'], ...
    'InitialCondition','X0','Position',[105 520 145 550]);
add_block('simulink/Signal Routing/Mux',[model '/State_Derivatives'], ...
    'Inputs','4','Position',[1510 380 1520 570]);

defs={
 'Driver_Environment','driver',{'Clock','Scenario'},{'environment'},[225 60];
 'Corner_Kinematics_Steering','kinematics',{'Vehicle_State','Driver_Environment','Parameters'},{'cornerMotion'},[410 110];
 'Double_Wishbone_Pushrod','suspension',{'Corner_Kinematics_Steering','Profile','Parameters','Kinematics_Table'},{'suspension'},[620 110];
 'Aerodynamics','aerodynamics',{'Vehicle_State','Driver_Environment','Parameters'},{'aero'},[820 15];
 'Four_Tire_Contacts','tires',{'Vehicle_State','Corner_Kinematics_Steering','Double_Wishbone_Pushrod','Driver_Environment','Profile','Parameters','Tire_Table'},{'tires'},[820 150];
 'Shaft_Kinematics','rotational_kinematics',{'Vehicle_State','Parameters'},{'shaftSpeeds'},[225 525];
 'Vehicle_Control','controls',{'Vehicle_State','Driver_Environment','Shaft_Kinematics','Parameters'},{'torqueRequest','brakeDemand'},[410 375];
 'DC_Power_Limits','electrical_limits',{'Vehicle_State','Profile','Parameters'},{'batteryLimits'},[410 525];
 'Single_Motor_Inverter','motor',{'Vehicle_Control/1','Shaft_Kinematics','DC_Power_Limits','Profile','Parameters','Motor_Table'},{'motor'},[620 420];
 'Reduction_Gear','gear',{'Single_Motor_Inverter','Shaft_Kinematics','Parameters'},{'gear'},[820 420];
 'Chain_Sprockets','chain',{'Reduction_Gear','Shaft_Kinematics','Parameters'},{'chain'},[1010 420];
 'Left_Right_Halfshafts','halfshafts',{'Vehicle_State','Parameters'},{'shaftTorques'},[1010 565];
 'Mechanical_LSD','differential',{'Vehicle_State','Chain_Sprockets','Shaft_Kinematics','Left_Right_Halfshafts','Profile','Parameters'},{'differentialDerivative','differential'},[1220 560];
 'Four_Wheel_Brakes','brakes',{'Vehicle_State','Vehicle_Control/2','Chain_Sprockets','Parameters'},{'frictionTorques'},[1220 320];
 'Sprung_Body_6DOF','body',{'Vehicle_State','Four_Tire_Contacts','Double_Wishbone_Pushrod','Corner_Kinematics_Steering','Aerodynamics','Four_Wheel_Brakes','Left_Right_Halfshafts','Parameters'},{'bodyDerivative','body'},[1400 85];
 'Four_Wheel_Inertias','wheels',{'Vehicle_State','Four_Tire_Contacts','Double_Wishbone_Pushrod','Four_Wheel_Brakes','Left_Right_Halfshafts','Parameters'},{'wheelDerivative','driveTorques'},[1400 235];
 'Battery_SOC_and_Thermal','battery',{'Vehicle_State','Single_Motor_Inverter','Driver_Environment','DC_Power_Limits','Profile','Parameters'},{'batteryDerivative','battery'},[1220 730];
 };
if onCourse
    defs(1,:)=[];
    fsd.addCourseDriver(model,"Driver_Environment","Vehicle_State/1","Parameters/1",c,opts.Route,false);
end
for i=1:size(defs,1)
    buildSubsystem(model,c,defs{i,1},defs{i,2},defs{i,3},defs{i,4},defs{i,5});
end
for i=1:size(defs,1)
    ports=defs{i,3};
    for j=1:numel(ports)
        source=ports{j};
        if ~contains(source,'/'), source=[source '/1']; end
        add_line(model,source,sprintf('%s/%d',defs{i,1},j),'autorouting','on');
    end
end
rates={'Sprung_Body_6DOF','Four_Wheel_Inertias','Battery_SOC_and_Thermal','Mechanical_LSD'};
for i=1:numel(rates)
    add_line(model,[rates{i} '/1'],sprintf('State_Derivatives/%d',i),'autorouting','on');
end
add_line(model,'State_Derivatives/1','Vehicle_State/1','autorouting','on');

logs={
 'Vehicle_State/1','states'; 'Sprung_Body_6DOF/2','vehicle'; 'Driver_Environment/1','environment';
 'Four_Tire_Contacts/1','tires'; 'Double_Wishbone_Pushrod/1','suspension';
 'Corner_Kinematics_Steering/1','kinematics'; 'Single_Motor_Inverter/1','motor';
 'Reduction_Gear/1','gear'; 'Chain_Sprockets/1','chain'; 'Mechanical_LSD/2','differential';
 'Four_Wheel_Inertias/2','driveTorques'; 'Battery_SOC_and_Thermal/2','battery';
 'Four_Wheel_Brakes/1','brakeTorques'; 'Shaft_Kinematics/1','shaftKinematics';
 'Aerodynamics/1','aerodynamics';
 };
for i=1:size(logs,1)
    sink=['Log_' logs{i,2}];
    y=28+52*(i-1);
    add_block('simulink/Sinks/To Workspace',[model '/' sink], ...
        'VariableName',logs{i,2},'SaveFormat','Timeseries','Decimation',num2str(round(0.010/c.step)), ...
        'Position',[1630 y 1750 y+26]);
    add_line(model,logs{i,1},[sink '/1'],'autorouting','on');
end
set_param(model,'SolverType','Fixed-step','Solver','ode4','FixedStep',num2str(c.step,16), ...
    'StopTime',num2str(c.duration),'ReturnWorkspaceOutputs','on','SaveTime','off','SaveOutput','off');
description=['Single-motor RWD. Mechanical reduced-order differential and shaft dynamics. ' ...
    'All team-unknown input values are provisional. SI coordinates and model interface documented in README.'];
set_param(model,'Description',description);
save_system(model,file);
fprintf('Saved %s\n',file);
end

function constant(model,name,value,position)
add_block('simulink/Sources/Constant',[model '/' name],'Value',value, ...
    'Position',[position position+[88 27]]);
end

function buildSubsystem(model,c,name,kernel,inputs,outputs,position)
target=[model '/' name];
height=max(48,12*(max(numel(inputs),numel(outputs))+1));
add_block('built-in/Subsystem',target,'Position',[position position+[154 height]]);
path=[target '/Equations'];
add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',[180 52 345 58+height]);
chart=find(sfroot,'-isa','Stateflow.EMChart','Path',path);
chart.Script=fsd.chartSource(fullfile(c.root,'kernels',[kernel '.m']),c);
for i=1:numel(inputs)
    input=regexp(inputs{i},'^[^/]+','match','once');
    y=30+40*i;
    add_block('built-in/Inport',[target '/' input],'Port',num2str(i),'Position',[25 y 60 y+16]);
    add_line(target,[input '/1'],sprintf('Equations/%d',i),'autorouting','on');
end
for i=1:numel(outputs)
    y=45+44*i;
    add_block('built-in/Outport',[target '/' outputs{i}],'Port',num2str(i),'Position',[455 y 490 y+16]);
    add_line(target,sprintf('Equations/%d',i),[outputs{i} '/1'],'autorouting','on');
end
end
