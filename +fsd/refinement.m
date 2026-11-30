function refinement(a,b,c,folder,scenario)
% Scales are physically interpretable tolerances for RMS inter-grid differences.
names=["u_mps";"yaw_radps";"roll_rad";"Fz_FL_N";"Fz_FR_N";"Fz_RL_N";"Fz_RR_N"; ...
    "omega_FL_radps";"omega_FR_radps";"omega_RL_radps";"omega_RR_radps";"LSD_radps"; ...
    "SOC";"TerminalEnergy_J";"RotationalEnergy_J"];
limit=[0.12;0.07;0.015;90;90;90;90;2;2;2;2;2;0.001;120;120];
stop=min([a.time(end),b.time(end),c.time(end)]);
t=(0:0.005:stop).';
p=fsd.config(scenario);
coarse=interp1(a.time,observe(a,p),t);
middle=interp1(b.time,observe(b,p),t);
fine=interp1(c.time,observe(c,p),t);
e1=rms(coarse-middle,1).';
e2=rms(middle-fine,1).';
rate=log2(max(e1,1e-12)./max(e2,1e-12));
rows=table(names,limit,e1,e2,e2./limit,rate, ...
    'VariableNames',{'Channel','RMSLimit_SI','CoarseMiddle_SI','MiddleFine_SI','RelativeToLimit','ObservedOrder'});
writetable(rows,fullfile(folder,"refinement-"+scenario+".csv"));
assert(all(e2<limit),'Fine history residual exceeded the declared physical allowance.');
assert(all(e2<=max(1.25*e1,0.10*limit)),'One or more material channels failed to refine.');
end

function data=observe(r,c)
p=c.p;
w=r.nativeOmega;
J=[p.motorJ 0 p.diffJ p.sideJ p.sideJ p.wheelJ p.wheelJ];
E=0.5*((w(:,1:7).^2)*J.'+p.shaftK*sum(w(:,8:9).^2,2));
data=[r.states(:,[7 12 4]),r.tires(:,9:12),r.states(:,21:24),r.differential(:,3),r.states(:,[25 30]),E];
end
