function verify_lite_refinement(folder,profile)
% Check time histories and world-frame force balance in two active maneuvers.
if ~isfolder(folder), mkdir(folder); end
for scenario=["StepSteer","SplitMu"]
    c=fs_config(profile,scenario);
    histories=cell(1,3);
    for level=1:3
        step=c.step/2^(level-1);
        options=struct('Duration',3,'Step',step,'SampleEvery',round(0.005/step));
        histories{level}=fsd.liteRun(c,options);
    end
    compareHistories(histories,fullfile(folder,scenario+"-history.csv"));
    checkPlanarForces(histories{3},c.p,fullfile(folder,scenario+"-planar-force.csv"));
end
end

function compareHistories(histories,file)
channel=["Forward speed";"Yaw rate";"Roll";"FL wheel";"FR wheel";"RL wheel";"RR wheel"; ...
    "LSD slip";"Pack SOC";"Terminal energy"];
unit=["m/s";"rad/s";"rad";"rad/s";"rad/s";"rad/s";"rad/s";"rad/s";"1";"J"];
allowance=[0.12;0.07;0.015;2;2;2;2;2;0.001;120];
fine=histories{3};
endTime=min(cellfun(@(r)r.time(end),histories));
t=fine.time(fine.time<=endTime);
coarse=interp1(histories{1}.time,observe(histories{1}),t);
middle=interp1(histories{2}.time,observe(histories{2}),t);
reference=interp1(fine.time,observe(fine),t);
coarseRms=sqrt(mean((coarse-middle).^2)).';
fineRms=sqrt(mean((middle-reference).^2)).';
ratio=fineRms./allowance;
order=log2(max(coarseRms,1e-12)./max(fineRms,1e-12));
writetable(table(channel,unit,allowance,coarseRms,fineRms,ratio,order),file);
assert(all(ratio<1),'A Lite history exceeded its physical RMS allowance.');
assert(all(fineRms<=max(1.25*coarseRms,0.05*allowance)), ...
    'A material Lite history error failed to refine.');
end

function data=observe(r)
x=r.states;
data=[x(:,[7 12 4 21:24]),x(:,31)-x(:,32),x(:,[25 30])];
end

function checkPlanarForces(r,p,file)
% Compare differentiated world position with externally logged road and aero forces.
% Tire forces use the yaw frame. Aero drag and downforce use chassis axes.
theta=r.states(:,5);
phi=r.states(:,4);
heading=r.states(:,6);
drag=r.aerodynamics(:,1);
down=r.aerodynamics(:,2);
longitudinal=sum(r.tires(:,1:4),2)+drag.*cos(theta)-down.*cos(phi).*sin(theta);
lateral=sum(r.tires(:,5:8),2)+down.*sin(phi);
world=[longitudinal.*cos(heading)-lateral.*sin(heading), ...
    longitudinal.*sin(heading)+lateral.*cos(heading)]/p.mass;
interval=diff(r.time);
velocity=diff(r.states(:,1:2))./interval;
measured=2*diff(velocity)./(interval(1:end-1)+interval(2:end));
expected=world(2:end-1,:);
error=measured-expected;
rmsError=sqrt(mean(error.^2,1));
reversedRms=sqrt(mean((measured+expected).^2,1));
allowance=0.15;
planar=table(["World X";"World Y"],rmsError.',reversedRms.',repmat(allowance,2,1), ...
    'VariableNames',{'Axis','Rms_mps2','ReverseForceRms_mps2','Allowance_mps2'});
writetable(planar,file);
assert(all(rmsError<allowance),'Position-derived acceleration disagrees with external forces.');
assert(max(reversedRms)>2*allowance,'The reversed force control escaped detection.');
end
