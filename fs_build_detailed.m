function [model,graph] = fs_build_detailed(folder,mechanics,opts)
% Build a separate model. FS_EV and the Baseline generator are immutable inputs.
arguments
    folder (1,1) string = ""
    mechanics (1,1) string {mustBeMember(mechanics,["Driveline","LosslessReference","Full"])} = "Driveline"
    opts.Route (:,4) double = zeros(0,4)
    opts.Parameters (1,1) struct = struct()
    opts.Duration (1,1) double = NaN
end
c=fsd.config("Acceleration",opts.Parameters);
if folder=="", folder=fullfile(c.root,"models"); end
folder=fsd.outputFolder(folder);
lossless=mechanics=="LosslessReference";
full=mechanics=="Full";
onCourse=~isempty(opts.Route);
model="FS_EV_Detailed";
if lossless, model="FS_EV_Detailed_Lossless"; end
if full, model="FS_EV_Detailed_Full"; end
if onCourse
    assert(full,'The native course driver requires the Full model.');
    model="FS_EV_Course_Detailed_Full";
    c=fsd.courseScenario(c,opts.Route,opts.Duration);
end
file=fullfile(folder,model+".slx");
if bdIsLoaded(model)
    assert(strcmp(get_param(model,'Dirty'),'off'),'Save open edits before rebuilding %s.',model);
    current=get_param(model,'FileName');
    assert(isempty(current) || strcmpi(current,file),'A distinct model is open as %s.',model);
    close_system(model,0);
end
fprintf('[%s] Building %s (%s)\n',stamp(),model,mechanics);
if full
    fsd.multibody(model,c);
else
    new_system(model);
end
load_system('simulink');
ws=get_param(model,'ModelWorkspace');
assignin(ws,'P',c.parameters.value);
assignin(ws,'DesignOverrides',opts.Parameters);
assignin(ws,'Cfg',c.variant);
assignin(ws,'Scenario',c.scenarioID);
assignin(ws,'KNC',c.knc);
assignin(ws,'TireMap',c.tireMap);
assignin(ws,'MotorMap',c.motorMap);
assignin(ws,'ReducedInitial',c.initial([1:22 25:30]));
assignin(ws,'ElectricalInitial',[c.initial(21:22);c.initial(25:30)]);
assignin(ws,'RearInitialOmega',c.initial(23));
assignin(ws,'RotorInitialOmega',c.initial(23)*c.p.gearRatio*c.p.chainRatio);
assignin(ws,'BodyInitialSpeed',c.initial(7));
assignin(ws,'LSDPreload',c.native.preloadNominal);
assignin(ws,'ChainBearingDrag',c.native.chainBearingDrag*double(~lossless));
assignin(ws,'ShaftInputFilter',c.native.shaftInputFilter);
assignin(ws,'MotorScale',1);
assignin(ws,'LoadScale',1);
assignin(ws,'RackTravelPerRad',c.native.rackTravelPerRad);
assignin(ws,'RackFilterTime',c.native.rackFilterTime);
assignin(ws,'SpringScale',1);
% The legacy front stiffness sweep keeps rest length fixed by default.
% A separate opt-in experiment preserves the nominal front preload.
assignin(ws,'PreserveSpringPreload',0);
assignin(ws,'WrenchFilterTime',c.native.wrenchFilterTime);
for i=1:6
    keys=["P","Cfg","Scenario","KNC","TireMap","MotorMap"];
    if (full && keys(i)=="KNC") || (onCourse && keys(i)=="Scenario"), continue; end
    constant(keys(i),keys(i),[30 35+48*(i-1)]);
end
constant("Motor_Scale","MotorScale",[30 370]);
constant("Load_Scale","LoadScale",[30 420]);
if ~onCourse
    add_block('simulink/Sources/Clock',model+"/Clock",'Position',[45 330 65 350]);
end
if full
    initial="ElectricalInitial";
    numRates='2';
else
    initial="ReducedInitial";
    numRates='3';
end
add_block('simulink/Continuous/Integrator',model+"/Integrated_States", ...
    'InitialCondition',initial,'Position',[150 520 184 550]);
add_block('simulink/Signal Routing/Mux',model+"/Rates",'Inputs',numRates,'Position',[1460 340 1470 520]);
graph=fsd.driveline(model,lossless,c);

kernel=fullfile(c.root,"kernels");
native=fullfile(c.root,"+fsd");
defs={
 "Driver","driver",kernel,["Clock","Scenario"],[200 50];
 "Aero","aerodynamics",kernel,["State_Assembly","Driver","P"],[720 60];
 "Control","controls",kernel,["State_Assembly","Driver","Native_Driveline/1","P"],[490 320];
 "DC_Limits","electrical_limits",kernel,["State_Assembly","Cfg","P"],[490 465];
 "Motor_Inverter","motor",kernel,["Control/1","Native_Driveline/1","DC_Limits","Cfg","P","MotorMap"],[715 330];
 "Battery","battery",kernel,["State_Assembly","Motor_Inverter","Driver","DC_Limits","Cfg","P"],[1210 690];
 "Brakes","brakeBlend",native,["State_Assembly","Control/2","Motor_Inverter","P"],[970 285];
 "Drive_Commands","drivelineCommands",native,["Motor_Inverter","Tires","Brakes","Motor_Scale","Load_Scale"],[925 430];
 "Shaft_Reaction","shaftReaction",native,"Native_Driveline/2",[1280 435];
 };
if full
    [suspensionDefs,suspensionLogs,bodyGraph,links]=fsd.multibodySignals(model,c);
    defs(1,:)={"Driver","nativeDriver",native,["Clock","Scenario"],[200 50]};
    defs=[defs;suspensionDefs];
    graph=[graph;bodyGraph];
    rates=["Front_Spin/1","Battery/1"];
else
    links=strings(0,2);
    defs=[defs;{
    "State_Assembly","stateReduced",native,["Integrated_States","Native_Driveline/1"],[260 520];
    "Corner_Kinematics","kinematics",kernel,["State_Assembly","Driver","P"],[410 140];
    "Suspension","suspension",kernel,["Corner_Kinematics","Cfg","P","KNC"],[625 145];
    "Tires","tires",kernel,["State_Assembly","Corner_Kinematics","Suspension","Driver","Cfg","P","TireMap"],[825 170];
    "Body_Dynamics","body",kernel,["State_Assembly","Tires","Suspension","Corner_Kinematics","Aero","Brakes","Shaft_Reaction/1","P"],[1390 90];
    "Wheel_Dynamics","wheelsReduced",native,["State_Assembly","Tires","Suspension","Brakes","P"],[1390 225];
    }];
    rates=["Body_Dynamics/1","Wheel_Dynamics/1","Battery/1"];
    suspensionLogs={"Suspension/1","suspension";"Corner_Kinematics/1","kinematics";"Body_Dynamics/2","vehicle"};
end
if onCourse, defs(1,:)=[]; end
for i=1:size(defs,1)
    extra=strings(1,0);
    if defs{i,2}=="nativeTires", extra=fullfile(kernel,"tires.m"); end
    if defs{i,2}=="nativeDriver", extra=fullfile(kernel,"driver.m"); end
    fsd.chart(model,defs{i,1},fullfile(defs{i,3},defs{i,2}+".m"),c,defs{i,5},extra);
end
if onCourse
    fsd.addCourseDriver(model,"Driver","State_Assembly/1","P/1",c,opts.Route,true);
end
for i=1:size(defs,1)
    inputs=defs{i,4};
    for j=1:numel(inputs)
        source=inputs(j);
        if ~contains(source,"/"), source=source+"/1"; end
        fsd.line(model,source,defs{i,1}+"/"+j);
    end
end
for i=1:size(links,1)
    fsd.line(model,links(i,1),links(i,2));
end
for i=1:numel(rates)
    fsd.line(model,rates(i),"Rates/"+i);
end
fsd.line(model,"Rates/1","Integrated_States/1");
% A Simscape physical network cannot participate in a direct-feedthrough
% Simulink algebraic loop (PS-Simulink measurement -> controller/tire load ->
% Simulink-PS commanded torque). Use strictly proper *scalar* continuous
% transfer functions on the three physical torque-command boundaries.
% The standard Transfer Fcn block does not accept a vector input, so split
% motor, RL tire/brake and RR tire/brake commands before the filters.
% Preserve the unfiltered physical torque/velocity measurements for audits.
assert(c.native.shaftInputFilter>0 && isfinite(c.native.shaftInputFilter), ...
    'Actuator filter time constant must be a finite positive value.');
add_block('simulink/Signal Routing/Demux',model+"/Drive_Actuator_Split", ...
    'Outputs','3','Position',[1030 565 1035 715]);
add_block('simulink/Signal Routing/Mux',model+"/Drive_Actuator_Merge", ...
    'Inputs','3','Position',[1210 565 1215 715]);
fsd.line(model,"Drive_Commands/1","Drive_Actuator_Split/1");
actuators=["Motor","RL_Contact_Brake","RR_Contact_Brake"];
for k=1:3
    filterName="Drive_Actuator_"+actuators(k);
    y=555+55*k;
    add_block('simulink/Continuous/Transfer Fcn',model+"/"+filterName, ...
        'Numerator','[1]','Denominator','[ShaftInputFilter 1]', ...
        'Position',[1080 y 1190 y+32]);
    fsd.line(model,"Drive_Actuator_Split/"+k,filterName+"/1");
    fsd.line(model,filterName+"/1","Drive_Actuator_Merge/"+k);
end
fsd.line(model,"Drive_Actuator_Merge/1","Native_Driveline/1");
logs={
    "State_Assembly/1","states";"Driver/1","environment";"Tires/1","tires";
    "Motor_Inverter/1","motor";"Brakes/1","brakeTorques";"Battery/2","battery";
    "Native_Driveline/1","nativeOmega";"Native_Driveline/2","nativeTorque";
    "Drive_Commands/1","driveCommands";"Shaft_Reaction/2","driveTorques";
    "Aero/1","aerodynamics";
    };
logs=[logs;suspensionLogs];
for i=1:size(logs,1)
    fsd.logSignal(model,logs{i,1},logs{i,2},[1690 22+40*i]);
end
set_param(model,'SolverType','Variable-step','Solver','ode15s', ...
    'MaxStep',num2str(c.native.mainMaxStep,16),'RelTol','1e-5','StopTime',num2str(c.duration), ...
    'ReturnWorkspaceOutputs','on','SaveTime','on','SaveOutput','off');
set_param(model,'Description',"Gate B "+mechanics+" vehicle. Provisional team parameters. Generated by fs_build_detailed.");
if full
    % Keep automated Gate B builds headless. Visualization can be enabled
    % interactively without changing the physical model or solver settings.
    set_param(model,'SimMechanicsOpenEditorOnUpdate','off');
end
save_system(model,file);
fprintf('[%s] Saved %s\n',stamp(),file);

    function constant(name,value,xy)
        add_block('simulink/Sources/Constant',model+"/"+name,'Value',value,'Position',[xy xy+[94 28]]);
    end
end

function value=stamp()
value=string(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
end
