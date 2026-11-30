function verify_full_contact_body_balance(folder)
% Algebraic Full body/tire interface fixture: actual fsd functions, no SLX.
% Native suspension dynamics and Full compile require separate guarded runs.
arguments
    folder (1,1) string
end
if ~isfolder(folder), mkdir(folder); end
c=fsd.config("Acceleration");
p=c.p;
tags=["FL","FR","RL","RR"];
weight=p.mass*p.g;
unsprung=[p.muF;p.muF;p.muR;p.muR];
sprung=p.mass-sum(unsprung);
expected=unsprung*p.g+sprung*p.g/[2*(p.a+p.b)]*[p.b;p.b;p.a;p.a];
rows=cell(0,4);

[hubs,chassis,d]=buildFrames(p,expected,0);
[tr,wrench,loads,x]=evaluate(hubs,chassis,d,c);
assert(max(abs(tr(:,3)-expected))<1e-7, ...
    'Native Full static tire forces do not match independent axle load distribution.');
[forceErr,momentErr]=wholeVehicleLoad(hubs,chassis,loads,p);
assert(forceErr<1e-7 && momentErr<1e-7, ...
    'Full static contact plus gravity is not in force/moment balance.');
assert(max(abs(x(1:9)))<1e-12, ...
    'Static chassis pose/velocity extraction does not match the physical frame.');
rows(end+1,:)={"all","static-equilibrium",forceErr,momentErr}; %#ok<AGROW>

for i=1:4
    raised=hubs;
    raised(3,i)=p.radius+0.02;
    [lift,wrenchLift,loadsLift]=evaluate(raised,chassis,d,c);
    assert(lift(i,3)==0 && ...
        max(abs(wrenchLift(6*i-5:6*i)))==0, ...
        'Liftoff retained force or moment at the chosen hub.');
    others=setdiff(1:4,i);
    assert(max(abs(lift(others,3)-expected(others)))<1e-7, ...
        'Liftoff changed unrelated contact forces.');
    assert(abs(sum(loadsLift(3,1:4))-(weight-expected(i)))<1e-7, ...
        'Liftoff did not remove the expected support force from the physical hub.');
    rows(end+1,:)={tags(i),"lift-off",0,0}; %#ok<AGROW>

    bumped=d;
    bump=0.002;
    bumped(8+i)=bump;
    [road,~,roadLoads]=evaluate(hubs,chassis,bumped,c);
    change=road(:,3)-tr(:,3);
    should=zeros(4,1);
    should(i)=p.tireK*bump;
    error=max(abs(change-should));
    assert(error<1e-7 && abs(roadLoads(3,i)-road(i,3))<1e-7, ...
        'Corner road bump failed to transfer local contact load to the upright.');
    rows(end+1,:)={tags(i),"road-bump",error,0}; %#ok<AGROW>
end

% An upward perturbation of the whole mechanism with fixed road reduces
% the support load by 4*k*heave, i.e. a downward restoring-force increment.
raised=hubs;
raised(3,:)=raised(3,:)+0.001;
higherChassis=chassis;
higherChassis(3)=higherChassis(3)+0.001;
[heave,~,loadsHeave,xHeave]=evaluate(raised,higherChassis,d,c);
expectedSum=weight-4*p.tireK*0.001;
heaveErr=abs(sum(heave(:,3))-expectedSum);
assert(heaveErr<1e-7 && abs(xHeave(3)-0.001)<1e-12, ...
    'Upward heave has wrong tire load or chassis state sign.');
assert(abs(sum(loadsHeave(3,1:4))-expectedSum)<1e-7, ...
    'Upright physical loads do not track upward chassis heave.');
rows(end+1,:)={"all","vertical-heave",heaveErr,0}; %#ok<AGROW>

for yaw=[-0.4 0.25 0.7]
    [turned,rotChassis,rotRoad]=buildFrames(p,expected,yaw);
    [turnedTire,~,turnedLoads,turnedState]=evaluate(turned,rotChassis,rotRoad,c);
    [fErr,mErr]=wholeVehicleLoad(turned,rotChassis,turnedLoads,p);
    assert(max(abs(turnedTire(:,3)-expected))<1e-7 && ...
        fErr<1e-7 && mErr<1e-7 && abs(turnedState(6)-yaw)<1e-12, ...
        'Yaw-rotated full vehicle broke static body equilibrium or state orientation.');
    rows(end+1,:)={"all","yaw-coordinate-invariance",fErr,mErr}; %#ok<AGROW>
end

% A missing or duplicated single contact channel must destroy the
% independently reconstructed total system force balance.
damaged=wrench;
damaged(3)=damaged(3)+100;
badLoads=reshape(fsd.bodyLoads(damaged,hubs(:),zeros(4,1),zeros(2,1), ...
    zeros(3,1),chassis),6,5);
[badForce,~]=wholeVehicleLoad(hubs,chassis,badLoads,p);
assert(abs(badForce-100)<1e-7, ...
    'Independent Full force-balance negative control escaped detection.');
rows(end+1,:)={"FL","duplicated-load-negative-control",badForce,100}; %#ok<AGROW>

result=cell2table(rows, ...
    'VariableNames',{'Corner','Case','AbsoluteForceError_N','MomentError_Nm'});
writetable(result,fullfile(folder,'full-contact-body-balance.csv'));
fprintf('PASS Full tire/contact/chassis algebraic coupling: %d checks.\n',height(result));
end

function [hubs,chassis,d]=buildFrames(p,expected,yaw)
R=[cos(yaw) -sin(yaw) 0;sin(yaw) cos(yaw) 0;0 0 1];
chassis=[0;0;p.h;zeros(3,1);R(:);zeros(3,1)];
hubs=zeros(18,4);
x=[p.a;p.a;-p.b;-p.b];
y=[p.trackF/2;-p.trackF/2;p.trackR/2;-p.trackR/2];
for i=1:4
    xyz=R*[x(i);y(i);0];
    hubs(1:3,i)=[xyz(1:2);p.radius-expected(i)/p.tireK];
    hubs(7:15,i)=R(:);
end
d=fsd.nativeDriver(0,1);
end

function [tr,wrench,loads,x]=evaluate(hubs,chassis,d,c)
z=zeros(8,1);
w=zeros(9,1);
x=fsd.stateMultibody(z,w,chassis,hubs(:),c.p);
[tr,~,wrench]=fsd.nativeTires(x,hubs(:),d,c.variant,c.p,c.tireMap);
loads=reshape(fsd.bodyLoads(wrench,hubs(:),zeros(4,1),zeros(2,1), ...
    zeros(3,1),chassis),6,5);
end

function [forceErr,momentErr]=wholeVehicleLoad(hubs,chassis,loads,p)
force=sum(loads(1:3,:),2)-[0;0;p.mass*p.g];
totalMoment=loads(4:6,5);
unsprung=[p.muF;p.muF;p.muR;p.muR];
for i=1:4
    r=hubs(1:3,i)-chassis(1:3);
    % Nominal source allocation: each corner's gravity acts near its
    % upright; sprung gravity acts through the chassis CG.
    totalMoment=totalMoment+cross(r,loads(1:3,i))+loads(4:6,i) ...
        +cross(r,[0;0;-unsprung(i)*p.g]);
end
forceErr=norm(force);
momentErr=norm(totalMoment);
end
