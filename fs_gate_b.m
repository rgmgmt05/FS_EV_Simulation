function report = fs_gate_b(suite)
% Host entry point. Each completed case records exact evidence before the next.
arguments
    suite (1,1) string {mustBeMember(suite,["smoke","initialization","full-smoke","driveline","full", ...
        "full-spring-causality","full-lsd-causality","full-corner-fl","full-corner-fr","full-corner-rl","full-corner-rr", ...
        "full-refine-stepsteer","full-refine-splitmu","full-refine-braking", ...
        "full-contact-recovery","full-acceleration75"])} = "smoke"
end
root=fileparts(mfilename('fullpath'));
folder=fullfile(root,'results','native-coupling',suite);
if ~isfolder(folder), mkdir(folder); end
logs=fullfile(folder,'run.log');
record=array2table(strings(0,3),'VariableNames',{'Case','Status','Detail'});
c=fsd.config("Acceleration");
mechanics="Driveline";
if startsWith(suite,"full"), mechanics="Full"; end
try
    [model,graph]=fs_build_detailed(folder,mechanics);
    writetable(graph,fullfile(folder,'physical-ports.csv'));
    writetable(fsd.inventory(model,mechanics),fullfile(folder,'block-inventory.csv'));
    status("Generate "+mechanics,"PASS",model);
catch problem
    status("Generate "+mechanics,"FAIL",string(getReport(problem,'extended','hyperlinks','off')));
    rethrow(problem);
end
if suite=="smoke"
    runCase("B1 smoke",model,"Acceleration",Duration=2);
elseif suite=="initialization"
    normal=runCase("Refine_A_Braking",model,"Braking",MaxStep=c.native.mainMaxStep);
    medium=runCase("Refine_B_Braking",model,"Braking",MaxStep=c.native.mainMaxStep/2);
    fine=runCase("Refine_C_Braking",model,"Braking",MaxStep=c.native.mainMaxStep/4);
    if ~isempty(normal) && ~isempty(medium) && ~isempty(fine)
        check("History refinement Braking",@() fsd.refinement(normal,medium,fine,folder,"Braking"));
    end
    runCase("Coast",model,"Coast");
    quick=runCase("Braking_Half_Lag",model,"Braking",ShaftLag=c.native.shaftInputFilter/2);
    slow=runCase("Braking_Double_Lag",model,"Braking",ShaftLag=2*c.native.shaftInputFilter);
    if ~isempty(normal) && ~isempty(quick) && ~isempty(slow)
        check("Braking actuation-lag sensitivity",@() fsd.checkLag(normal,{quick,slow},folder));
    end
elseif suite=="full-smoke"
    runCase("Static",model,"Static");
    runCase("B2 smoke",model,"Acceleration",Duration=2);
    check("Four-corner K&C against fixture",@() fsd.checkKinematics(model,c,folder));
elseif startsWith(suite,"full-corner-")
    corner="Corner_"+upper(extractAfter(suite,"full-corner-"));
    runCase(corner,model,corner);
elseif suite=="full-lsd-causality"
    checkLsdAndControls();
elseif startsWith(suite,"full-refine-")
    scenario=extractAfter(suite,"full-refine-");
    scenarios=["StepSteer","SplitMu","Braking"];
    runRefinement(scenarios(strcmpi(scenarios,scenario)));
elseif suite=="full-contact-recovery"
    runCase("LostContact",model,"LostContact");
elseif suite=="full-acceleration75"
    [~,fullConfig,raw]=runCase("Acceleration",model,"Acceleration");
    if ~isempty(raw)
        check("Export Full and Lite traces for independent scoring",@() exportAcceleration(raw,fullConfig,folder));
    end
elseif suite=="full-spring-causality"
    % A targeted three-run causal experiment isolates front spring rate
    % from the static preload change in the existing fixed-length sweep.
    [normal,c0]=runCase("Nominal_Front_PreloadMatched",model,"Bump", ...
        SpringScale=1,PreserveSpringPreload=1);
    [soft,c1]=runCase("Soft_Front_PreloadMatched",model,"Bump", ...
        SpringScale=0.75,PreserveSpringPreload=1);
    [stiff,c2]=runCase("Stiff_Front_PreloadMatched",model,"Bump", ...
        SpringScale=1.25,PreserveSpringPreload=1);
    if ~isempty(normal) && ~isempty(soft) && ~isempty(stiff)
        check("Measured Full spring force and chassis causal response", ...
            @() fsd.checkSpringCausality(normal,soft,stiff,{c0,c1,c2},folder));
        compareBaseline("Bump",normal);
    end
else
    scenarios=readtable(fullfile(root,"config","scenarios.csv"),'TextType','string');
    for scenario=scenarios.name.'
        r=runCase(scenario,model,scenario);
        if ~isempty(r)
            compareBaseline(scenario,r);
        end
    end
    runCase("Coast",model,"Coast");
    checkLsdAndControls();
    if suite=="driveline"
        try
            [reference,refGraph]=fs_build_detailed(folder,"LosslessReference");
            writetable(refGraph,fullfile(folder,'lossless-ports.csv'));
            runCase("Lossless_Reference",reference,"Acceleration",Duration=3);
        catch problem
            status("Generate lossless reference","FAIL",string(getReport(problem,'extended','hyperlinks','off')));
        end
    else
        check("Four-corner K&C against fixture",@() fsd.checkKinematics(model,c,folder));
        runCase("Static",model,"Static");
        for corner=["FL","FR","RL","RR"]
            runCase("Corner_"+corner,model,"Corner_"+corner);
        end
        runCase("LostContact",model,"LostContact");
        soft=runCase("Soft_Front_Springs",model,"Bump",SpringScale=0.75);
        stiff=runCase("Stiff_Front_Springs",model,"Bump",SpringScale=1.25);
        if ~isempty(soft) && ~isempty(stiff)
            check("Spring stiffness changes chassis motion",@() checkSprings(soft,stiff));
        end
    end
    for scenario=["StepSteer","SplitMu","Braking"]
        runRefinement(scenario);
    end
end
report=record;
assert(all(record.Status=="PASS"),'One or more Gate B tests failed. Review %s.',folder);

    function runRefinement(scenario)
        a=runCase("Refine_A_"+scenario,model,scenario,MaxStep=c.native.mainMaxStep);
        b=runCase("Refine_B_"+scenario,model,scenario,MaxStep=c.native.mainMaxStep/2);
        d=runCase("Refine_C_"+scenario,model,scenario,MaxStep=c.native.mainMaxStep/4);
        if ~isempty(a) && ~isempty(b) && ~isempty(d)
            check("History refinement "+scenario,@() fsd.refinement(a,b,d,folder,scenario));
        end
    end

    function [r,cfg,raw]=runCase(name,target,scenario,varargin)
        r=[];
        cfg=[];
        raw=[];
        status(name,"START","MATLAB compilation and simulation");
        try
            [raw,cfg]=fsd.simulate(target,scenario,varargin{:});
            save(fullfile(folder,name+".mat"),'raw','cfg');
            if endsWith(target,"_Full") && (name=="B2 smoke" || name=="Static")
                % Observe actual applied-vs-requested forces on physical frames.
                fsd.exportFullWrenchHistory(raw,fullfile(folder,name+"-wrench-history.csv"));
            end
            status(name+" run","PASS",compose("%g s, %d points",raw.time(end),numel(raw.time)));
            initial=fsd.initialState(raw,cfg);
            writetable(initial,fullfile(folder,name+"-initial-state.csv"));
            rotorOmega=cfg.initial(23)*cfg.p.gearRatio*cfg.p.chainRatio;
            targets=fsd.initialTargets(target,cfg.initial(23),rotorOmega);
            writetable(targets,fullfile(folder,name+"-initial-targets.csv"));
            warnings=raw.startWarnings;
            if isempty(warnings), warnings="None"; end
            writelines(warnings,fullfile(folder,name+"-start-warnings.txt"));
            assert(all(initial.AbsoluteError<=initial.Tolerance), ...
                'Observed initial speed, twist or energy is outside its tolerance.');
            if scenario=="Braking" || scenario=="Coast"
                assert(isempty(raw.startWarnings),'Initialization diagnostics were emitted. See the start-warnings file.');
            end
            lossless=endsWith(target,"_Lossless");
            work=fsd.rotationalBalance(raw,cfg,lossless);
            writetable(work,fullfile(folder,name+"-energy.csv"));
            fsd.vehicleChecks(raw,cfg,name);
            if endsWith(target,"_Full"), fsd.chassisChecks(raw,cfg,name,folder); end
            status(name+" physics","PASS",compose("Peak energy residual %.5g J",max(abs(work.Residual_J))));
            if name=="Acceleration" || endsWith(name,"smoke")
                check("Energy residual plot "+name,@() fsd.energyPlot(work,fullfile(folder,name+"-energy.png")));
            end
            r=raw;
        catch problem
            status(name,"FAIL",string(getReport(problem,'extended','hyperlinks','off')));
        end
    end
    function negativeControl()
        name="Negative control: disconnected tire/brake load";
        try
            [r,cfg]=fsd.simulate(model,"Acceleration",Duration=2,LoadScale=0);
            % Refuse to count an uncompiled or unrelated failure as rejection.
            assert(trapz(r.time,sum(abs(r.tires(:,15:16)),2))>1,'Negative control had negligible tire torque.');
            expected=r.tires(:,15:16)-r.brakeTorques(:,3:4);
            measured=r.nativeTorque(:,10:11);
            delta=trapz(r.time,sum(abs(measured-expected),2));
            scale=trapz(r.time,sum(abs(expected),2));
            assert(delta>=0.15+0.02*scale,'Disabled load incorrectly passed the port impulse criterion.');
            save(fullfile(folder,'negative-control.mat'),'r','cfg','delta','scale');
            status(name,"PASS",compose("Compiled and ran, and rejected impulse error %.5g N*m*s",delta));
        catch problem
            status(name,"FAIL",string(getReport(problem,'extended','hyperlinks','off')));
        end
    end
    function checkLsdAndControls()
        zero=runCase("Zero_Motor",model,"Acceleration",Duration=2,MotorScale=0);
        if ~isempty(zero)
            check("Zero-energy limit",@() assert(max(abs(zero.nativeTorque(:,1)))<0.01 ...
                && max(abs(zero.vehicle(:,1)))<0.02,'Vehicle accelerated with no motor work.'));
        end
        negativeControl();
        lo=runCase("Preload_Low",model,"SplitMu",Preload=c.native.preloadLow);
        hi=runCase("Preload_High",model,"SplitMu",Preload=c.native.preloadHigh);
        if ~isempty(lo) && ~isempty(hi)
            check("Preload changes whole-car response",@() checkPreload(lo,hi,folder));
        end
    end
    function compareBaseline(scenario,r)
        try
            baselineProfile="Detailed";
            if mechanics=="Full", baselineProfile="Baseline"; end
            b=fs_run(baselineProfile,scenario);
            sample=(0:0.01:min(r.time(end),b.time(end))).';
            x=interp1(r.time,r.states,sample);
            x0=interp1(b.time,b.states,sample);
            t=array2table([sample x(:,7) x0(:,7) x(:,12) x0(:,12) x(:,4) x0(:,4)], ...
                'VariableNames',{'Time_s','NativeU_mps','ReducedU_mps','NativeYaw_radps', ...
                'ReducedYaw_radps','NativeRoll_rad','ReducedRoll_rad'});
            writetable(t,fullfile(folder,scenario+"-baseline-comparison.csv"));
            status("Baseline comparison "+scenario,"PASS","Matched scenario; reduced profile "+baselineProfile);
        catch problem
            status("Baseline comparison "+scenario,"FAIL",string(getReport(problem,'extended','hyperlinks','off')));
        end
    end
    function check(name,test)
        try
            test();
            status(name,"PASS","");
        catch problem
            status(name,"FAIL",string(getReport(problem,'extended','hyperlinks','off')));
        end
    end
    function status(name,value,detail)
        entry=sprintf('[%s] %s %s %s\n',string(datetime('now')),value,name,detail);
        fprintf('%s',entry);
        fd=fopen(logs,'a','n','UTF-8');
        assert(fd>=0,'Cannot write Gate B log.');
        cleanup=onCleanup(@() fclose(fd));
        fprintf(fd,'%s',entry);
        if value~="START", record(end+1,:)={name,value,detail}; end
        writetable(record,fullfile(folder,'tests.csv'));
    end
end

function exportAcceleration(full,fullConfig,folder)
[lite,liteConfig]=fs_lite_run(fullConfig.profile,"Acceleration");
fs_event_trace(full,fullfile(folder,"full-trace.csv"),fullConfig);
fs_event_trace(lite,fullfile(folder,"lite-trace.csv"),liteConfig);
end

function checkPreload(lo,hi,folder)
ta=(0:0.005:min(lo.time(end),hi.time(end))).';
loSlip=interp1(lo.time,lo.differential(:,3),ta);
hiSlip=interp1(hi.time,hi.differential(:,3),ta);
loRms=rms(loSlip);
hiRms=rms(hiSlip);
du=interp1(lo.time,lo.states(:,7),ta)-interp1(hi.time,hi.states(:,7),ta);
speedDifference=rms(du);
writetable(table(loRms,hiRms,speedDifference, ...
    'VariableNames',{'LowPreloadSlipRMS_radps','HighPreloadSlipRMS_radps','SpeedDifferenceRMS_mps'}), ...
    fullfile(folder,'lsd-causality.csv'));
assert(hiRms<loRms-0.1,'Higher preload did not reduce split-mu differential slip.');
assert(speedDifference>0.02,'Changing the LSD preload had a negligible effect on vehicle speed.');
end

function checkSprings(soft,stiff)
ta=(1.25:0.005:3).';
dz=interp1(soft.time,soft.states(:,3),ta)-interp1(stiff.time,stiff.states(:,3),ta);
assert(rms(dz)>1e-4,'Changing the front spring stiffness had negligible chassis response.');
end
