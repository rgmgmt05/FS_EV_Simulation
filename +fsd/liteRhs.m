function [dx,o] = liteRhs(t,x,c,d)
%LITERHS Full 34-state coupled *reduced-order* FS EV dynamics.
% This is a Simscape-free execution backend for the exact kernels used
% by fs_build('Baseline'/'Detailed'); it does not create an independent
% high-fidelity Multibody mechanism or substitute a single-track model.
%
% State owners: 1:12 chassis 6DOF, 13:20 four unsprung vertical states,
% 21:24 four wheel spins, 25:30 battery/thermal, 31:34 LSD suns and twists.
% The physical coupling chain is:
% body->corner kinematics->suspension->tire force->wheel acceleration;
% the equal/opposing suspension reactions enter chassis body().
% Rear wheel spin->halfshafts->mechanical LSD->motor/gear/chain torque.
%
% d is an optional 14-element driver/road/environment signal; supplying
% it is useful for controlled signed perturbation experiments.
if nargin<4
    d=driver(t,c.scenarioID);
end
x=x(:); d=d(:);
assert(numel(x)==34 && numel(d)==14,'Expected 34 states and 14 driver inputs.');
p=c.p;
cfg=c.variant;
kin=rotational_kinematics(x,p);
[request,brakeDemand]=controls(x,d,kin,p);
limits=electrical_limits(x,cfg,p);
m=motor(request,kin,limits,cfg,p,c.motorMap);
g=gear(m,kin,p);
chainTorque=chain(g,kin,p);
shaft=halfshafts(x,p);
[diffRate,diffObs]=differential(x,chainTorque,kin,shaft,cfg,p);
br=brakes(x,brakeDemand,chainTorque,p);
k=kinematics(x,d,p);
s=suspension(k,cfg,p,c.knc);
a=aerodynamics(x,d,p);
tr=tires(x,k,s,d,cfg,p,c.tireMap);
[bodyRate,bodyObs]=body(x,tr,s,k,a,br,shaft,p);
[wheelRate,drive]=wheels(x,tr,s,br,shaft,p);
[batteryRate,batteryObs]=battery(x,m,d,limits,cfg,p);
dx=[bodyRate;wheelRate;batteryRate;diffRate];
assert(numel(dx)==34 && all(isfinite(dx)),'Non-finite Lite coupled vehicle state rate.');
if nargout>1
    o=struct('body',bodyObs,'tires',tr,'suspension',s, ...
        'kinematics',k,'driver',d,'motor',m,'gear',g, ...
        'chain',chainTorque,'differential',diffObs,'brakes',br, ...
        'battery',batteryObs,'driveTorques',drive, ...
        'shaftTorques',shaft,'aerodynamics',a);
end
end
