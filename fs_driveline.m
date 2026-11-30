function result = fs_driveline()
% Generate the native mechanical bench and compare clutch LSD with the open differential.
c=fs_config;
p=c.p;
result=table;
for kind=["Open","LSD"]
    model="FS_EV_Driveline_"+kind;
    file=fullfile(c.root,'models',model+".slx");
    bench(model,file,p,kind);
    in=Simulink.SimulationInput(model);
    out=sim(in);
    logs={out.motorSpeed,out.gearSpeed,out.carrierSpeed,out.leftSunSpeed,out.rightSunSpeed,...
        out.leftWheelSpeed,out.rightWheelSpeed};
    t=(0:0.002:2.5).';
    w=zeros(numel(t),numel(logs));
    for i=1:numel(logs)
        [ts,ix]=unique(logs{i}.Time,'last');
        w(:,i)=interp1(ts,logs{i}.Data(ix),t);
    end
    assert(all(isfinite(w),'all'),'Nonfinite speeds on Simscape bench.');
    assert(max(abs(w(:,1)-p.gearRatio*w(:,2)))<1e-4,'Gear speed ratio mismatch.');
    assert(max(abs(w(:,2)-p.chainRatio*w(:,3)))<1e-4,'Sprocket speed ratio mismatch.');
    assert(max(abs(abs(mean(w(:,4:5),2))-abs(w(:,3))))<1e-4,'Bevel gear carrier constraint mismatch.');
    assert(w(end,1)>10 && all(abs(w(end,6:7))>1),'Shafts did not transmit power.');
    diffEnd=mean(abs(w(t>2,4)-w(t>2,5)));
    result=[result;table(kind,w(end,1),w(end,6),w(end,7),diffEnd,...
        'VariableNames',{'Type','Motor_rad_s','LeftWheel_rad_s','RightWheel_rad_s','MeanDiff_rad_s'})]; %#ok<AGROW>
    trace=array2table([t,w],'VariableNames',{'Time_s','Motor_rad_s','Gear_rad_s','Carrier_rad_s', ...
        'LeftSun_rad_s','RightSun_rad_s','LeftWheel_rad_s','RightWheel_rad_s'});
    writetable(trace,fullfile(c.root,'results',"driveline-"+kind+".csv"));
end
assert(result.MeanDiff_rad_s(1)>1 && result.MeanDiff_rad_s(2)<0.8*result.MeanDiff_rad_s(1), ...
    'Native clutch did not reduce differential speed on the asymmetric bench.');
writetable(result,fullfile(c.root,'results','driveline-bench.csv'));
disp(result);
end

function bench(model,file,p,kind)
if bdIsLoaded(model)
    current=get_param(model,'FileName');
    assert(isempty(current) || strcmpi(current,file),'An unrelated model is open.');
    close_system(model,0);
end
new_system(model);
load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
foundation="fl_lib/Mechanical/Rotational Elements/";
utils="nesl_utility/";
motor=block(model,"fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source","Motor_Torque",[225 190]);
rot=block(model,foundation+"Inertia","Rotor_Inertia",[295 120],'inertia',n(p.motorJ));
gear=block(model,"sdl_lib/Gears/Simple Gear","Reduction_Gear",[350 190],...
    'ratio',n(p.gearRatio),'rotation_direction','sdl.enum.shaftOutputDirection.same',...
    'friction_model','sdl.enum.gear_efficiencies_load.constant','efficiency',n(p.gearEta));
chain=block(model,"sdl_lib/Couplings & Drives/Chain Drive","Chain_Sprockets",[465 190],...
    'radius_a',n(1000*p.benchSprocketA),'radius_b',n(1000*p.benchSprocketA*p.chainRatio));
if kind=="Open", lib="Differential"; else, lib="Limited-Slip Differential"; end
diff=block(model,"sdl_lib/Gears/"+lib,"Differential",[590 190],'cd_ratio','1');
ref=block(model,foundation+"Mechanical Rotational Reference","Reference",[230 345]);
solver=block(model,utils+"Solver Configuration","Solver",[125 305]);
command=block(model,"simulink/Sources/Step","Torque_Command",[36 190],...
    'Time','0.05','Before','0','After',n(p.benchTorque));
conv=block(model,utils+"Simulink-PS Converter","Torque_SI",[123 190],'Unit','N*m');
connect= @simscape.addConnection;
add_line(model,'Torque_Command/1','Torque_SI/1','autorouting','on');
connect(conv,only(conv),motor,"S");
connect(ref,only(ref),motor,"C");
connect(ref,only(ref),solver,only(solver));
connect(motor,"R",rot,"I");
connect(motor,"R",gear,"B");
connect(gear,"F",chain,"A");
connect(chain,"B",diff,"D");
nodes=[motor gear chain diff diff];
ports=["R" "F" "B" "S1" "S2"];
for j=1:2
    labels=["Left","Right"];
    tag=labels(j);
    baseY=105+210*(j-1);
    sun=block(model,foundation+"Inertia",tag+"_Side_Inertia",[680 baseY],'inertia',n(p.sideJ));
    shaft=block(model,foundation+"Rotational Spring",tag+"_Shaft_Stiffness",[765 baseY],...
        'spr_rate',n(p.shaftK));
    damper=block(model,foundation+"Rotational Damper",tag+"_Shaft_Damping",[765 baseY+56],...
        'D',n(p.shaftC));
    tire=block(model,foundation+"Inertia",tag+"_Wheel_Inertia",[925 baseY],...
        'inertia',n(p.wheelJ));
    resistance=[p.benchLoadL p.benchLoadR];
    load=block(model,foundation+"Rotational Damper",tag+"_Wheel_Load",[925 baseY+58],...
        'D',n(resistance(j)));
    connect(diff,"S"+j,sun,"I");
    connect(sun,"I",shaft,"R");
    connect(sun,"I",damper,"R");
    connect(shaft,"C",tire,"I");
    connect(shaft,"C",damper,"C");
    connect(tire,"I",load,"R");
    connect(load,"C",ref,only(ref));
    nodes(5+j)=tire; ports(5+j)="I";
end
labels=["motor","gear","carrier","leftSun","rightSun","leftWheel","rightWheel"];
for j=1:numel(labels)
    y=65+60*j;
    key=labels(j);
    sensor=block(model,"fl_lib/Mechanical/Mechanical Sensors/Ideal Rotational Motion Sensor",...
        key+"_sensor",[1130 y],'position_port','false');
    conv=block(model,utils+"PS-Simulink Converter",key+"_SI",[1230 y],'Unit','rad/s');
    out=block(model,"simulink/Sinks/To Workspace",key+"_log",[1320 y],...
        'SaveFormat','Timeseries','VariableName',key+"Speed");
    connect(nodes(j),ports(j),sensor,"R");
    connect(ref,only(ref),sensor,"C");
    connect(sensor,"W",conv,only(conv));
    add_line(model,get_param(conv,'PortHandles').Outport,get_param(out,'PortHandles').Inport,'autorouting','on');
end
set_param(model,'Solver','ode15s','MaxStep','0.002','RelTol','1e-6','StopTime','2.5', ...
    'ReturnWorkspaceOutputs','on');
save_system(model,file);
end

function name=block(model,source,key,xy,varargin)
name=model+"/"+key;
add_block(source,name,'Position',[xy xy+[55 36]],varargin{:});
end

function label=only(block)
ports=simscape.connectionPortProperties(block);
assert(isscalar(ports),'Expected one physical port on %s.',block);
label=ports.Name;
end

function value=n(x)
value=num2str(x,16);
end
