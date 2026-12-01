function verify_gate_b1_start(folder,targetMode)
% Isolate initialization targets in the native drivetrain with zero external torque inputs.
model="FS_GateB1_Start";
assert(~bdIsLoaded(model),'Close the existing %s fixture.',model);
load_system('simulink');
new_system(model);
cleanup=onCleanup(@() close_system(model,0)); %#ok<NASGU>
c=fsd.config("Braking");
if endsWith(targetMode,"rest")
    c=fsd.config("Acceleration");
end
wheelOmega=c.initial(7)/c.p.radius;
ratio=c.p.gearRatio*c.p.chainRatio;
ws=get_param(model,'ModelWorkspace');
assignin(ws,'RearInitialOmega',wheelOmega);
assignin(ws,'RotorInitialOmega',wheelOmega*ratio);
assignin(ws,'LSDPreload',c.native.preloadNominal);
lossless=targetMode=="open-reference";
assignin(ws,'ChainBearingDrag',c.native.chainBearingDrag*double(~lossless && targetMode~="zero-chain-drag"));
assignin(ws,'ShaftInputFilter',c.native.shaftInputFilter);
graph=fsd.driveline(model,lossless,c,startsWith(targetMode,"production-"));
native=model+"/Native_Driveline/";
switch targetMode
    case {"rest","stock","zero-chain-drag","open-reference","production-rest","production-seeded"}
        % Keep the production targets without alteration.
    case {"locked-rotor","locked-seeded"}
        set_param(native+"Carrier_Inertia",'w_specify','off');
        set_param(native+"Rotor_Inertia",'w',num2str(wheelOmega*ratio,16), ...
            'w_specify','on','w_priority','High');
        if targetMode=="locked-seeded"
            for name=["Carrier_Inertia","RL_Sun_Inertia","RR_Sun_Inertia"]
                set_param(native+name,'w','RearInitialOmega','w_specify','on','w_priority','Low');
            end
        end
    case "unlocked-left-sun"
        set_param(native+"Clutch_LSD",'initial_state_locked','sdl.enum.initial_lock.unlocked');
        set_param(native+"RL_Sun_Inertia",'w','RearInitialOmega','w_specify','on','w_priority','High');
    otherwise
        error('fsd:UnknownDrivelineStart','Unknown drivetrain start fixture %s.',targetMode);
end
add_block('simulink/Sources/Constant',model+"/Zero_Torque",'Value','zeros(3,1)');
fsd.line(model,"Zero_Torque/1","Native_Driveline/1");
fsd.logSignal(model,"Native_Driveline/1","nativeOmega",[1300 420]);
fsd.logSignal(model,"Native_Driveline/2","nativeTorque",[1300 470]);
set_param(model,'Solver','ode15s','MaxStep','0.0002','RelTol','1e-5','StopTime','0.02', ...
    'ReturnWorkspaceOutputs','on','SaveTime','on','SaveOutput','off');
save_system(model,fullfile(folder,model+".slx"));
writetable(graph,fullfile(folder,'physical-ports.csv'));
writetable(fsd.initialTargets(model,wheelOmega,wheelOmega*ratio),fullfile(folder,'initial-targets.csv'));
fittedMode="Open reference";
if ~lossless
    fittedMode=string(get_param(native+"Clutch_LSD",'initial_state_locked'));
end
writelines(["Target fixture: "+targetMode;"Initial clutch mode: "+fittedMode],fullfile(folder,'configuration.txt'));
fprintf('START %s zero-command startup and 0.02 s simulation\n',targetMode);
out=sim(model);
omega=out.get("nativeOmega");
torque=out.get("nativeTorque");
observed=history(omega);
through=history(torque);
assert(omega.Time(1)==0 && abs(omega.Time(end)-0.02)<1e-9 && size(observed,2)==9, ...
    'The drivetrain fixture did not record all requested samples.');
assert(isequal(omega.Time(:),torque.Time(:)) && size(through,2)==11, ...
    'The drivetrain fixture did not align the torque and speed logs.');
expected=[wheelOmega*ratio wheelOmega*c.p.chainRatio repmat(wheelOmega,1,5) 0 0 ...
    0.5*c.p.motorJ*(wheelOmega*ratio)^2];
actual=[observed(1,:) 0.5*c.p.motorJ*observed(1,1)^2];
errorMagnitude=abs(actual-expected);
tolerance=[repmat(0.05,1,7) 1e-5 1e-5 0.5];
labels=["Rotor","GearOutput","Carrier","RL_Sun","RR_Sun","RL_Wheel","RR_Wheel","RL_Twist","RR_Twist","RotorEnergy"];
units=[repmat("rad/s",1,7) "rad" "rad" "J"];
result=table(labels.',units.',expected.',actual.',errorMagnitude.',tolerance.', ...
    'VariableNames',{'Quantity','Unit','Expected','Measured','AbsoluteError','Tolerance'});
writetable(result,fullfile(folder,'initial-states.csv'));
signals=[omega.Time(:),observed,through];
save(fullfile(folder,'history.mat'),'signals');
warnings=out.SimulationMetadata.ExecutionInfo.WarningDiagnostics;
messages=strings(0,1);
for i=1:numel(warnings)
    item=warnings(i);
    if strcmp(item.SimulationPhase,'Initialization') || ...
            (isscalar(item.SimulationTime) && item.SimulationTime<=1e-8)
        messages(end+1,1)=strtrim(string(evalc('disp(item.Diagnostic)'))); %#ok<AGROW>
    end
end
writelines(messages,fullfile(folder,'initialization-warnings.txt'));
assert(isempty(messages),'The fixture emitted initialization warnings.');
assert(all(errorMagnitude<=tolerance),'The fixture exceeded the established initialization tolerances.');
assert(max(abs(through(:,[1 10 11])),[],'all')<0.01,'A torque source applied a nonzero command.');
if endsWith(targetMode,"rest")
    assert(max(abs(observed),[],'all')<0.05,'The zero-speed fixture failed to remain at rest.');
end
fprintf('PASS %s zero-command startup and 0.02 s simulation\n',targetMode);
end

function data=history(signal)
count=numel(signal.Time);
if signal.IsTimeFirst
    data=reshape(signal.Data,count,[]);
else
    data=reshape(signal.Data,[],count).';
end
end
