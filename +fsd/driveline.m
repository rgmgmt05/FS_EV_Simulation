function graph = driveline(model,lossless,c,seedSpeeds)
% Simscape rotational graph with measured through torques and independent inertias.
if nargin<4, seedSpeeds=~lossless; end
parent=model+"/Native_Driveline";
add_block('built-in/Subsystem',parent,'Position',[1000 420 1225 540]);
load_system('fl_lib'); load_system('nesl_utility'); load_system('sdl_lib');
foundation="fl_lib/Mechanical/Rotational Elements/";
utility="nesl_utility/";
sensors="fl_lib/Mechanical/Mechanical Sensors/";
torqueSource="fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source";
edges=strings(0,4);
p=c.p;

put("built-in/Inport","Commands",'Port','1');
put("simulink/Signal Routing/Demux","Inputs",'Outputs','3');
fsd.line(parent,"Commands/1","Inputs/1");
put("built-in/Outport","Omega",'Port','1');
put("built-in/Outport","Torque",'Port','2');
put("simulink/Signal Routing/Mux","SpeedAndTwist",'Inputs','9');
put("simulink/Signal Routing/Mux","MeasuredTorques",'Inputs','11');
fsd.line(parent,"SpeedAndTwist/1","Omega/1");
fsd.line(parent,"MeasuredTorques/1","Torque/1");

ground=put(foundation+"Mechanical Rotational Reference","Reference");
solver=put(utility+"Solver Configuration","Solver");
physical(ground,one(ground),solver,one(solver));
motor=actuator("Motor",1);
rotor=put(foundation+"Inertia","Rotor_Inertia",'inertia',n(p.motorJ));
if seedSpeeds
    set_param(rotor,'w','RotorInitialOmega','w_specify','on','w_priority','High');
end
gearArguments={'ratio',n(p.gearRatio),'rotation_direction','sdl.enum.shaftOutputDirection.same'};
if ~lossless
    gearArguments=[gearArguments {'friction_model','sdl.enum.gear_efficiencies_load.constant','efficiency',n(p.gearEta)}];
end
gear=put("sdl_lib/Gears/Simple Gear","Reduction_Gear",gearArguments{:});
chain=put("sdl_lib/Couplings & Drives/Chain Drive","Chain_Sprockets", ...
    'radius_a',n(1000*p.benchSprocketA),'radius_b',n(1000*p.benchSprocketA*p.chainRatio), ...
    'mu_visc_a','ChainBearingDrag','mu_visc_b','ChainBearingDrag');
if lossless
    diff=put("sdl_lib/Gears/Differential","Open_Reference",'cd_ratio','1');
else
    diff=put("sdl_lib/Gears/Limited-Slip Differential","Clutch_LSD", ...
        'cd_ratio','1','force_preload','LSDPreload', ...
        'initial_state_locked','sdl.enum.initial_lock.locked');
end
% The rotor and independent road wheels own high-priority velocity targets.
% A locked clutch sets equal sun speeds. Seed the dependent rates consistently.
carrier=put(foundation+"Inertia","Carrier_Inertia",'inertia',n(p.diffJ), ...
    'w','RearInitialOmega','w_specify','on','w_priority','High');
if seedSpeeds, set_param(carrier,'w_priority','Low'); end
through("Motor_Out",motor,"R",rotor,"I",1);
through("Gear_In",rotor,"I",gear,"B",2);
through("Gear_Out",gear,"F",chain,"A",3);
through("Chain_Out",chain,"B",carrier,"I",4);
through("Diff_In",carrier,"I",diff,"D",5);
motion("Rotor",rotor,"I",ground,one(ground),1,false);
motion("Gear_Out",gear,"F",ground,one(ground),2,false);
motion("Carrier",carrier,"I",ground,one(ground),3,false);

for j=1:2
    tags=["RL","RR"];
    tag=tags(j);
    sun=put(foundation+"Inertia",tag+"_Sun_Inertia",'inertia',n(p.sideJ));
    if seedSpeeds
        set_param(sun,'w','RearInitialOmega','w_specify','on','w_priority','Low');
    elseif lossless && j==1
        % With the clutch removed, carrier speed and one sun set both outputs.
        set_param(sun,'w','RearInitialOmega','w_specify','on','w_priority','High');
    end
    spring=put(foundation+"Rotational Spring",tag+"_Shaft_Spring",'spr_rate',n(p.shaftK), ...
        'phi','0','phi_specify','on','phi_priority','High');
    if lossless
        damping=0;
    else
        damping=p.shaftC;
    end
    shaftDamper=put(foundation+"Rotational Damper",tag+"_Shaft_Damper",'D',n(damping));
    wheel=put(foundation+"Inertia",tag+"_Wheel_Inertia",'inertia',n(p.wheelJ), ...
        'w','RearInitialOmega','w_specify','on','w_priority','High');
    load=actuator(tag+"_Contact_Brake",j+1);
    through(tag+"_Sun_Out",diff,"S"+j,sun,"I",5+j);
    physical(sun,"I",spring,"R");
    physical(sun,"I",shaftDamper,"R");
    physical(spring,"C",shaftDamper,"C");
    through(tag+"_Wheel_In",spring,"C",wheel,"I",7+j);
    through(tag+"_Load_In",load,"R",wheel,"I",9+j);
    motion(tag+"_Sun",sun,"I",ground,one(ground),3+j,false);
    motion(tag+"_Wheel",wheel,"I",ground,one(ground),5+j,false);
    motion(tag+"_Twist",sun,"I",spring,"C",7+j,true);
end
graph=array2table(edges,'VariableNames',{'Block_A','Port_A','Block_B','Port_B'});

    function path=put(source,name,varargin)
        path=parent+"/"+name;
        k=numel(find_system(parent,'SearchDepth',1,'Type','Block'))-1;
        corner=[50+150*mod(k,10),40+70*floor(k/10)];
        add_block(source,path,'Position',[corner corner+[107 36]],varargin{:});
    end
    function physical(a,aPort,b,bPort)
        simscape.addConnection(a,aPort,b,bPort);
        edges(end+1,:)=[a,aPort,b,bPort]; %#ok<AGROW>
    end
    function path=actuator(name,input)
        path=put(torqueSource,name+"_Torque_Source");
        converter=put(utility+"Simulink-PS Converter",name+"_Torque_Cmd", ...
            'Unit','N*m','FilteringAndDerivatives','filter','InputFilterTimeConstant','ShaftInputFilter');
        fsd.line(parent,"Inputs/"+input,leaf(converter)+"/1");
        physical(converter,one(converter),path,"S");
        physical(ground,one(ground),path,"C");
    end
    function through(name,a,aPort,b,bPort,channel)
        probe=put(sensors+"Ideal Torque Sensor","Torque_"+name);
        physical(a,aPort,probe,"R");
        physical(probe,"C",b,bPort);
        measure(probe,"T","Nm_"+name,"N*m","MeasuredTorques",channel);
    end
    function motion(name,a,aPort,b,bPort,channel,angle)
        probe=put(sensors+"Ideal Rotational Motion Sensor","Motion_"+name, ...
            'position_port',bool(angle),'velocity_port',bool(~angle));
        physical(a,aPort,probe,"R");
        physical(b,bPort,probe,"C");
        if angle
            measure(probe,"A","Rad_"+name,"rad","SpeedAndTwist",channel);
        else
            measure(probe,"W","RadSec_"+name,"rad/s","SpeedAndTwist",channel);
        end
    end
    function measure(probe,port,name,unit,bus,channel)
        converter=put(utility+"PS-Simulink Converter",name,'Unit',unit);
        physical(probe,port,converter,one(converter));
        fsd.line(parent,leaf(converter)+"/1",bus+"/"+channel);
    end
end

function port=one(block)
properties=simscape.connectionPortProperties(block);
assert(isscalar(properties),'Expected one physical port on %s.',block);
port=properties.Name;
end

function name=leaf(path)
pieces=split(path,"/");
name=pieces(end);
end

function v=n(x)
v=num2str(x,16);
end

function v=bool(x)
if x, v='true'; else, v='false'; end
end
