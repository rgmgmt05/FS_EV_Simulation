function verify_gate_b2_ports(runSubsystem,logFile)
% Exercise R2025b Multibody port names, converters, and measured signals.
arguments
    runSubsystem (1,1) logical = false
    logFile (1,1) string = ""
end
model="FS_GateB2_Port_Verification";
assert(~bdIsLoaded(model),'Close the existing %s model before running this fixture.',model);
load_system('sm_lib');
load_system('nesl_utility');
xyz=[0.1;0.2;0.3];
new_system(model);
cleanup=onCleanup(@() close_system(model,0)); %#ok<NASGU>
fid=1;
if logFile~=""
    fid=fopen(logFile,'w','n','UTF-8');
    assert(fid>=0,'Cannot open port verification log.');
    logCleanup=onCleanup(@() fclose(fid)); %#ok<NASGU>
end
note('MATLAB %s | Gate B2 port verification\n',version);
world=add("sm_lib/Frames and Transforms/World Frame","World");
offset=add("sm_lib/Frames and Transforms/Rigid Transform","Offset", ...
    'TranslationMethod','Cartesian','TranslationCartesianOffset',mat2str(xyz.'));
solver=add("nesl_utility/Solver Configuration","Solver");
solverPorts=simscape.connectionPortProperties(solver);
assert(isscalar(solverPorts),'Expected one solver configuration port.');
couple(world,"W",offset,"B");
couple(world,"W",solver,solverPorts.Name);
slider=add("sm_lib/Joints/Prismatic Joint","Slide", ...
    'MotionActuationMode','InputMotion','TorqueActuationMode','ComputedTorque');
body=add("sm_lib/Body Elements/Brick Solid","Body");
bodyPorts=simscape.connectionPortProperties(body);
assert(isscalar(bodyPorts),'Expected one solid frame port.');
couple(offset,"F",slider,"B");
couple(slider,"F",body,bodyPorts.Name);
sliderPorts=simscape.connectionPortProperties(slider);
sliderNames=string({sliderPorts.Name});
motionPort=sliderNames(~ismember(sliderNames,["B","F"]));
assert(isscalar(motionPort),'Expected one prismatic motion input.');
command(slider,motionPort,"slidePosition","m",0);
set_param(model+"/slidePosition_Command_SI", ...
    'FilteringAndDerivatives','filter','SimscapeFilterOrder','2','InputFilterTimeConstant','0.005');

sensor=add("sm_lib/Frames and Transforms/Transform Sensor","Transform", ...
    'MeasurementFrame','Base','SenseZ','on','SenseXYZ','on','SenseXYZDot','on', ...
    'SenseXYZDDot','on','SenseR','on','SenseOmega','on','SenseDist','on','SenseDistDot','on');
couple(model+"/World","W",sensor,"B");
couple(slider,"F",sensor,"F");
labels=["z","p","v","a","R","w","dst","vdst"];
names=["z_out","p_out","v_out","a_out","R_out","w_out","dst_out","vdst_out"];
signals=["height","position","velocity","acceleration","rotation","omega","distance","distanceRate"];
units=["m","m","m/s","m/s^2","1","rad/s","m","m/s"];
for k=1:numel(labels)
    assert(fsd.physicalPortName(sensor,labels(k))==names(k),'Unexpected API name for %s.',labels(k));
    measure(sensor,labels(k),signals(k),units(k));
end
try
    fsd.physicalPortName(sensor,"unused_port");
    error('fsd:UnexpectedPort','Missing port was accepted.');
catch problem
    assert(strcmp(problem.identifier,'fsd:PhysicalPortLookup'),'Expected a missing-port diagnostic.');
end
spring=add("sm_lib/Forces and Torques/Spring and Damper Force","Spring", ...
    'SpringStiffness','1000','DampingCoefficient','100','NaturalLength','0.5','SenseForce','on');
couple(model+"/World","W",spring,"B");
couple(slider,"F",spring,"F");
measure(spring,"fm","springForce","N");

wrench=add("sm_lib/Forces and Torques/External Force and Torque","Wrench", ...
    'EnableForce','on','EnableTorque','on','ForceResolutionFrame','World','TorqueResolutionFrame','World');
couple(slider,"F",wrench,"F");
command(wrench,"f","forceIn","N",[1;2;3]);
command(wrench,"t","torqueIn","N*m",[4;5;6]);
note('PASS Multibody port unit checks\n');
if runSubsystem
    set_param(model,'Solver','ode15s','StopTime','0.01', ...
        'ReturnWorkspaceOutputs','on','SaveTime','on','SimMechanicsOpenEditorOnUpdate','off');
    note('START Multibody port subsystem simulation\n');
    try
        result=sim(model);
    catch problem
        note('FAIL %s\n',getReport(problem,'extended','hyperlinks','off'));
        rethrow(problem)
    end
    assert(abs(result.tout(end)-0.01)<1e-9,'Port fixture did not reach stop time.');
    check("height",xyz(3)); check("position",xyz); check("distance",norm(xyz));
    check("velocity",zeros(3,1)); check("acceleration",zeros(3,1));
    check("rotation",eye(3)); check("omega",zeros(3,1)); check("distanceRate",0);
    check("springForce",1000*(0.5-norm(xyz)));
    note('PASS Multibody port subsystem simulation\n');
end

    function path=add(source,name,varargin)
        path=model+"/"+name;
        add_block(source,path,varargin{:});
    end
    function couple(a,first,b,second)
        ap=fsd.physicalPortName(a,first);
        bp=fsd.physicalPortName(b,second);
        note('%s %s [%s] -> %s %s [%s]\n',a,first,ap,b,second,bp);
        simscape.addConnection(a,ap,b,bp);
    end
    function measure(source,port,name,unit)
        converter=add("nesl_utility/PS-Simulink Converter",name+"_SI",'Unit',unit);
        props=simscape.connectionPortProperties(converter);
        assert(isscalar(props),'Expected a single PS converter port.');
        couple(source,port,converter,props.Name);
        fsd.logSignal(model,name+"_SI/1",name,[200 100]);
    end
    function command(target,port,name,unit,value)
        source=add("simulink/Sources/Constant",name+"_Command",'Value',mat2str(value));
        converter=add("nesl_utility/Simulink-PS Converter",name+"_Command_SI",'Unit',unit);
        fsd.line(model,name+"_Command/1",name+"_Command_SI/1");
        props=simscape.connectionPortProperties(converter);
        assert(isscalar(props),'Expected a single Simulink converter port.');
        couple(converter,props.Name,target,port);
        assert(getSimulinkBlockHandle(source)>0);
    end
    function check(name,expected)
        signal=result.get(name);
        count=numel(signal.Time);
        if signal.IsTimeFirst
            values=reshape(signal.Data,count,[]);
            actual=values(end,:).';
        else
            values=reshape(signal.Data,[],count);
            actual=values(:,end);
        end
        assert(numel(actual)==numel(expected) && max(abs(actual-expected(:)))<1e-8, ...
            'Port fixture value differs for %s.',name);
        note('PASS %s = %s\n',name,mat2str(actual.',8));
    end
    function note(format,varargin)
        fprintf(fid,format,varargin{:});
        if fid~=1, fprintf(format,varargin{:}); end
    end
end
