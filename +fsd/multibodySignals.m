function [defs,logs,graph,links] = multibodySignals(model,c)
% Signal boundary of the assembled Multibody chassis. Physical frames carry reactions.
load_system('sm_lib'); load_system('nesl_utility');
p=c.p;
assert(c.native.wrenchFilterTime>0,'Multibody wrench filter time must be positive.');
native=fullfile(c.root,"+fsd");
edges=strings(0,4);
links=strings(0,2);
corners=["FL","FR","RL","RR"];
world=model+"/World";
hpAll=readtable(fullfile(c.root,"config","hardpoints.csv"),'TextType','string');
cornerMass=[p.muF;p.muF;p.muR;p.muR];
fz0=(p.mass-sum(cornerMass))*p.g/(2*(p.a+p.b))*[p.b;p.b;p.a;p.a];
nominalContact=fz0+cornerMass*p.g;
[~,mid]=min(abs(c.knc(:,1)));

setMask(model+"/Chassis_6DOF","PxVelocityTargetValue","BodyInitialSpeed");
rack=model+"/Rack_Prismatic";
setMask(rack,["PzMotionActuationMode","MotionActuationMode"],"InputMotion");
setMask(rack,["PzTorqueActuationMode","TorqueActuationMode"],"ComputedTorque");
rackIn=block("nesl_utility/Simulink-PS Converter","Rack_Travel_SI",'Unit','m', ...
    'FilteringAndDerivatives','filter','SimscapeFilterOrder','2','InputFilterTimeConstant','RackFilterTime');
rackPorts=simscape.connectionPortProperties(rack);
portNames=string({rackPorts.Name});
rackCommandPort=portNames(~ismember(portNames,["B","F"]));
assert(isscalar(rackCommandPort),'Rack must expose exactly one physical motion input.');
physical(rackIn,one(rackIn),rack,rackCommandPort);
links(end+1,:)=["Rack_Command/1","Rack_Travel_SI/1"];
rackSensor=block(resolveBlock("Frames and Transforms","Transform Sensor"),"Rack_Travel_Sensor", ...
    'MeasurementFrame','Base','SenseZ','on');
physical(rack,"B",rackSensor,"B");
physical(rack,"F",rackSensor,"F");
rackOut=convert(rackSensor,"z","Rack_Travel_Measured","m");

[bodyPacket,bodyAcceleration]=motionPacket("Chassis",model+"/Chassis_Probe",true);
block("simulink/Signal Routing/Mux","Native_Hubs",'Inputs','4');
block("simulink/Signal Routing/Mux","Native_Springs",'Inputs','12');
block("simulink/Signal Routing/Mux","Applied_Wrenches",'Inputs','10');
block("simulink/Signal Routing/Demux","Body_Load_Channels",'Outputs','[6 6 6 6 6]');
links(end+1,:)=["Body_Loads/1","Body_Load_Channels/1"];
attachWrench("Chassis_Wrench",model+"/Chassis_Probe",5,0);
shaftLengths=zeros(4,1);
springNatural=zeros(4,1);
for i=1:4
    tag=corners(i);
    hub=model+"/"+tag+"_Hub_Probe";
    packet=motionPacket(tag,hub,false);
    fsd.line(model,packet,"Native_Hubs/"+i);
    attachWrench(tag+"_Contact_Wrench",hub,i,nominalContact(i));
    anchor=model+"/"+tag+"_Spring_Anchor";
    damper=model+"/"+tag+"_Damper_Probe";
    if i<=2
        axle="Front"; rate=p.springF; damp=p.damperF; mr=c.knc(mid,5);
        stiffness=num2str(rate,16)+"*SpringScale";
    else
        axle="Rear"; rate=p.springR; damp=p.damperR; mr=c.knc(mid,9);
        stiffness=num2str(rate,16);
    end
    hp=hpAll(hpAll.axle==axle,:);
    spring0=norm(hp{hp.point=="shock_fixed",3:5}-hp{hp.point=="rocker_shock",3:5});
    shaftLengths(i)=spring0;
    natural=spring0+fz0(i)/rate/mr;
    springNatural(i)=natural;
    % Preserve the original fixed natural-length mode by default.
    % In the separate preload-matched experiment, changing the front
    % stiffness must not also change force at nominal spring length.
    naturalExpression=num2str(natural,16);
    if i<=2
        extension=natural-spring0;
        naturalExpression=num2str(spring0,16)+"+"+num2str(extension,16)+ ...
            "*(1+PreserveSpringPreload*(1/SpringScale-1))";
    end
    springSource=resolveBlock("Forces and Torques","Spring and Damper Force");
    spring=block(springSource,tag+"_Spring_Damper",'SpringStiffness',stiffness, ...
        'DampingCoefficient',num2str(damp,16),'NaturalLength',naturalExpression,'SenseForce','on');
    physical(anchor,"F",spring,"B");
    physical(damper,"F",spring,"F");
    measure=block(resolveBlock("Frames and Transforms","Transform Sensor"),tag+"_Damper_Motion", ...
        'SenseDist','on','SenseDistDot','on');
    physical(anchor,"F",measure,"B");
    physical(damper,"F",measure,"F");
    force=convert(spring,"fm",tag+"_Damper_Force","N");
    len=convert(measure,"dst",tag+"_Damper_Length","m");
    vel=convert(measure,"vdst",tag+"_Damper_Rate","m/s");
    fsd.line(model,force,"Native_Springs/"+(3*i-2));
    fsd.line(model,len,"Native_Springs/"+(3*i-1));
    fsd.line(model,vel,"Native_Springs/"+(3*i));
end
ws=get_param(model,'ModelWorkspace');
assignin(ws,'SpringNominalLengths',shaftLengths);
assignin(ws,'SpringNaturalLengths',springNatural);
add_block("simulink/Sources/Constant",model+"/Spring_Nominal",'Value','SpringNominalLengths', ...
    'Position',[200 970 290 996]);
add_block("simulink/Sources/Constant",model+"/Rack_Travel_Scale",'Value','RackTravelPerRad', ...
    'Position',[30 975 130 1000]);
defs={
    "Rack_Command","rackCommand",native,["Driver","Rack_Travel_Scale"],[420 955];
    "State_Assembly","stateMultibody",native,["Integrated_States","Native_Driveline/1",bodyPacket,"Native_Hubs","P"],[290 530];
    "Tires","nativeTires",native,["State_Assembly","Native_Hubs","Driver","Cfg","P","TireMap"],[810 170];
    "Front_Spin","frontSpin",native,["Tires","Brakes","P"],[1390 230];
    "Body_Observation","chassisObservation",native,["State_Assembly",bodyPacket,bodyAcceleration],[1400 90];
    "Body_Loads","bodyLoads",native,["Tires/3","Native_Hubs","Brakes","Shaft_Reaction/1","Aero",bodyPacket],[915 65];
    "Spring_Observation","springObservation",native,["Native_Springs","Spring_Nominal","Tires/2"],[1260 585];
    };
logs={
    "Tires/2","kinematics";"Tires/3","nativeWrench";"Spring_Observation/1","suspension";
    "Body_Observation/1","vehicle";"Native_Springs/1","springMotion";
    "Native_Hubs/1","hubMotion";bodyPacket,"chassisMotion";rackOut,"rackMotion";
    "Body_Loads/1","requestedWrenches";"Applied_Wrenches/1","appliedWrenches";
    };
graph=array2table(edges,'VariableNames',{'Block_A','Port_A','Block_B','Port_B'});

    function path=block(source,name,varargin)
        path=model+"/"+name;
        row=numel(edges);
        xy=[80+mod(row,9)*150 1080+floor(row/9)*65];
        add_block(source,path,'Position',[xy xy+[108 36]],varargin{:});
    end
    function physical(a,aPort,b,bPort)
        sourceName=fsd.physicalPortName(a,aPort);
        targetName=fsd.physicalPortName(b,bPort);
        simscape.addConnection(a,sourceName,b,targetName);
        edges(end+1,:)=[a,sourceName,b,targetName];
    end
    function sig=convert(sensor,port,name,unit)
        path=block("nesl_utility/PS-Simulink Converter",name,'Unit',unit);
        physical(sensor,port,path,one(path));
        sig=name+"/1";
    end
    function [sig,acc]=motionPacket(tag,follower,recordAcceleration)
        sensor=block(resolveBlock("Frames and Transforms","Transform Sensor"),tag+"_Pose_Sensor", ...
            'MeasurementFrame','World','SenseXYZ','on','SenseXYZDot','on','SenseR','on','SenseOmega','on');
        if recordAcceleration, set_param(sensor,'SenseXYZDDot','on'); end
        physical(world,"W",sensor,"B");
        physical(follower,"F",sensor,"F");
        sigs=[
            convert(sensor,"p",tag+"_Position","m")
            convert(sensor,"v",tag+"_Velocity","m/s")
            convert(sensor,"R",tag+"_Rotation","1")
            convert(sensor,"w",tag+"_Angular_Velocity","rad/s")
            ];
        key=tag+"_Motion_Packet";
        path=fsd.chart(model,key,fullfile(native,"packMotion.m"),c,[720 1060+100*numel(edges)]);
        for idx=1:numel(sigs)
            fsd.line(model,sigs(idx),key+"/"+idx);
        end
        sig=key+"/1";
        acc="";
        if recordAcceleration, acc=convert(sensor,"a",tag+"_Acceleration","m/s^2"); end
        assert(getSimulinkBlockHandle(path)>0);
    end
    function attachWrench(tag,frame,channel,initialNormal)
        wrench=block(resolveBlock("Forces and Torques","External Force and Torque"),tag, ...
            'EnableForce','on','EnableTorque','on','ForceResolutionFrame','World','TorqueResolutionFrame','World');
        % A strictly proper vector filter prevents the motion-to-load feedback
        % path from becoming a Simulink–Multibody algebraic loop.
        filter=tag+"_Filter";
        block("simulink/Continuous/State-Space",filter, ...
            'A','-eye(6)/WrenchFilterTime','B','eye(6)/WrenchFilterTime', ...
            'C','eye(6)','D','zeros(6)','X0',mat2str([0;0;initialNormal;0;0;0],16));
        split=tag+"_Split";
        block("simulink/Signal Routing/Demux",split,'Outputs','[3 3]');
        fsd.line(model,filter+"/1",split+"/1");
        links(end+1,:)=["Body_Load_Channels/"+channel,filter+"/1"];
        f=block("nesl_utility/Simulink-PS Converter",tag+"_N",'Unit','N');
        m=block("nesl_utility/Simulink-PS Converter",tag+"_Nm",'Unit','N*m');
        fsd.line(model,split+"/1",tag+"_N/1");
        fsd.line(model,split+"/2",tag+"_Nm/1");
        physical(frame,"F",wrench,"F");
        physical(f,one(f),wrench,"f");
        physical(m,one(m),wrench,"t");
        % The converters have no input filter. Log the incoming SI signals;
        % Simscape compilation forbids a converter-to-converter PS branch.
        fsd.line(model,split+"/1","Applied_Wrenches/"+(2*channel-1));
        fsd.line(model,split+"/2","Applied_Wrenches/"+(2*channel));
    end
end

function port=one(block)
p=simscape.connectionPortProperties(block);
assert(isscalar(p),'Expected one physical port on %s.',block);
port=p.Name;
end

function setMask(block,options,value)
keys=fieldnames(get_param(block,'ObjectParameters'));
present=options(ismember(options,keys));
assert(~isempty(present),'%s lacks required parameter %s.',block,strjoin(options,", "));
set_param(block,present(1),value);
end

function path=resolveBlock(group,name)
path="sm_lib/"+group+"/"+name;
if getSimulinkBlockHandle(path)>0, return; end
pattern="^"+replace(name," ","\s+")+"$";
matches=find_system('sm_lib','SearchDepth',5,'FollowLinks','on','RegExp','on','Name',pattern);
assert(isscalar(matches),'Could not resolve the Simscape library block %s.',name);
path=string(matches{1});
end
