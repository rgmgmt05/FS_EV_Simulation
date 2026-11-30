function verify_gate_b2_geometry(folder,scope,nativeOnly)
% Compile one diagnostic partition of the same moving Full chassis.
arguments
    folder (1,1) string
    scope (1,1) string
    nativeOnly (1,1) logical = false
end
switch scope
    case "chassis"
        corners=strings(1,0);
    case "front-left"
        corners="FL";
    case "rear-left"
        corners="RL";
    case "front-pair"
        corners=["FL","FR"];
    case "rear-pair"
        corners=["RL","RR"];
    case "four"
        corners=["FL","FR","RL","RR"];
    otherwise
        error('fsd:UnknownGeometryScope','Unknown compile fixture scope %s.',scope);
end
model="FS_GateB2_"+replace(scope,"-","_");
assert(~bdIsLoaded(model),'Close the existing %s diagnostic model.',model);
cleanup=onCleanup(@() closeGenerated(model)); %#ok<NASGU>
logFile=fullfile(folder,'geometry-stages.log');
phase="configure-fixture";
record("START");
try
    c=fsd.config("Acceleration");
    record("PASS");
    if nativeOnly
        phase="construct-mechanism";
        record("START");
        [mechanism,targets]=fsd.multibody("",c,corners);
        componentNames=string(mechanism.ComponentNames);
        expectRack=any(ismember(corners,["FL","FR"]));
        actualRack=any(componentNames=="Steering_Rack");
        actualPrismatic=any(componentNames=="Rack_Prismatic");
        assert(actualRack==expectRack && actualPrismatic==expectRack, ...
            'fsd:UnexpectedSteeringRack', ...
            'Native partition %s has inconsistent rack components.',scope);
        record("PASS","components="+string(numel(componentNames)) + ...
            ", steering-rack="+string(actualRack));
        phase="compile-mechanism";
        record("START");
        compiled=compile(mechanism);
        record("PASS");
        phase="assemble-mechanism";
        record("START");
        state=computeState(compiled,targets);
        record("STATE",string(state.Status));
        assert(state.Status==simscape.multibody.StateStatus.Valid, ...
            'fsd:InvalidNativeAssembly','Native assembly did not satisfy kinematic constraints.');
        height=value(jointPrimitivePosition(compiled,"Chassis_6DOF/Pz",state),"m");
        target=c.p.h-c.p.mass*c.p.g/(4*c.p.tireK);
        tolerance=1e-6;
        writetable(table(target,height,tolerance, ...
            'VariableNames',{'TargetHeight_m','AssembledHeight_m','Tolerance_m'}), ...
            fullfile(folder,'initial-assembly.csv'));
        assert(isfinite(height) && abs(height-target)<tolerance, ...
            'fsd:NativeAssemblyHeightMismatch','Native chassis height %g m misses target %g m.',height,target);
        record("PASS");
        return
    end
    phase="generate-diagram";
    record("START");
    fsd.multibody(model,c,corners);
    set_param(model,'Solver','ode15s','MaxStep',num2str(c.native.mainMaxStep,16), ...
        'RelTol','1e-5','SimMechanicsOpenEditorOnUpdate','off');
    save_system(model,fullfile(folder,model+".slx"));
    record("PASS");
    phase="diagram-update";
    record("START");
    set_param(model,'SimulationCommand','update');
    record("PASS");
catch problem
    record("FAIL");
    rethrow(problem)
end

    function record(outcome,detail)
        if nargin<2, detail=""; end
        timestamp=datetime('now','TimeZone','UTC','Format','yyyy-MM-dd HH:mm:ss.SSS Z');
        line=compose("[%s] %s %s %s %s %s",string(timestamp),outcome,scope,phase,strjoin(corners,","),detail);
        writelines(line,logFile,'WriteMode','append');
        fprintf('%s\n',line);
    end
end

function closeGenerated(model)
if bdIsLoaded(model), close_system(model,0); end
end
