function chassisChecks(r,c,name,folder)
x=r.states;
[hubWork,patchWork]=fsd.contactPower(r,c);
powerError=max(abs(hubWork-patchWork),[],'all');
assert(powerError<1e-6*(1+max(abs(patchWork),[],'all')), ...
    'Contact wrench and axle work are not conjugate.');
normal=r.tires(:,9:12);
measured=r.chassisMotion;
t=r.time;
[interface,impulseRelative,momentRelative]=wrenchAudit(r);
writetable(interface,fullfile(folder,name+"-chassis-work.csv"));
assert(impulseRelative<0.02 && momentRelative<0.03, ...
    'Applied native wrench impulse deviates from the command (force %.3g, moment %.3g).', ...
    impulseRelative,momentRelative);
sample=(0:0.005:t(end)).';
obs=interp1(t,measured,sample);
v=diff(obs(:,1:3))./diff(sample);
atMid=(obs(2:end,4:6)+obs(1:end-1,4:6))/2;
assert(max(rms(v-atMid,1))<0.12,'Native chassis position and measured velocity disagree.');
lengths=r.springMotion(:,2:3:end);
rates=r.springMotion(:,3:3:end);
axial=r.springMotion(:,1:3:end);
damping=[c.p.damperF c.p.damperF c.p.damperR c.p.damperR];
stiffness=[c.p.springF c.p.springF c.p.springR c.p.springR];
stiffness(1:2)=stiffness(1:2)*c.native.springScaleActual;
stored=0.5*sum(stiffness.*(lengths-c.native.springNatural).^2,2);
delivered=sum(axial.*rates,2);
dissipated=sum(rates.^2.*damping,2);
E=cumtrapz(t,delivered+dissipated)+(stored-stored(1));
scale=trapz(t,abs(delivered)+dissipated);
assert(max(abs(E))<3+0.02*scale,'Native spring-damper work residual exceeded tolerance.');
damperStroke=r.suspension(:,13:16);
hubTravel=zeros(numel(t),4);
for i=1:4
    hub=r.hubMotion(:,18*i-17:18*i);
    % The third column of the rotation matrix is chassis vertical in world axes.
    hubTravel(:,i)=sum(measured(:,13:15).*(hub(:,1:3)-measured(:,1:3)),2) ...
        -(c.p.radius-c.p.h);
end
corners=["FL";"FR";"RL";"RR"];
[extreme,ix]=max(abs(hubTravel),[],1);
signed=hubTravel(sub2ind(size(hubTravel),ix,1:4));
travel=table(corners,signed.',t(ix(:)),repmat(c.native.worstBumpTravel,4,1), ...
    'VariableNames',{'Corner','ExtremeTravel_m','Time_s','ValidatedAbsoluteTravel_m'});
writetable(travel,fullfile(folder,name+"-hub-travel.csv"));
[largest,corner]=max(extreme);
assert(largest<=c.native.worstBumpTravel, ...
    '%s hub travel reached %.3f mm at %.3f s. Validated travel is ±%.3f mm.', ...
    corners(corner),1000*signed(corner),t(ix(corner)),1000*c.native.worstBumpTravel);
spring=table(t,delivered,dissipated,stored,E, ...
    'VariableNames',{'Time_s','SpringWorkRate_W','DamperLoss_W','SpringStored_J','SpringResidual_J'});
writetable(spring,fullfile(folder,name+"-spring-energy.csv"));
if name=="Static"
    last=t>t(end)-0.4;
    weight=c.p.mass*c.p.g;
    assert(abs(mean(sum(normal(last,:),2))-weight)<0.06*weight,'Total static tire load is inconsistent with weight.');
    assert(mean(abs(x(last,3)))<c.native.bodyHeightAbsTolerance,'Static chassis ride height is out of range.');
    assert(mean(abs(measured(last,6)))<0.025,'Chassis did not settle vertically.');
elseif name=="LostContact"
    assert(min(normal(t>1 & t<1.3,1))<1 && mean(normal(t>2,1))>100, ...
        'Left front tire did not lose and regain contact.');
elseif startsWith(name,"Corner_")
    i=find(["FL","FR","RL","RR"]==extractAfter(name,"Corner_"));
    assert(isscalar(i));
    q=damperStroke-damperStroke(1,:);
    assert(max(q(:,i))>1e-3 && min(q(:,i))<-1e-3,'Corner lacks bump and rebound.');
    assert(max(abs(x(:,4)))>1e-3,'Corner excitation did not reach the moving chassis.');
elseif c.scenario=="Acceleration" && name~="Zero_Motor"
    delta=sum(normal(:,3:4),2)-sum(normal(:,1:2),2);
    assert(mean(delta(t>1.5))>delta(1)+100,'Forward acceleration did not transfer load rearward.');
elseif c.scenario=="Braking"
    front=sum(normal(:,1:2),2);
    assert(max(front(t>1.4))>front(1)+100,'Braking did not transfer load forward.');
end
end

function [result,forceError,momentError] = wrenchAudit(r)
% Work uses the applied physical signals and native frame velocities.
t=r.time;
applied=zeros(numel(t),5);
shaftSupport=zeros(numel(t),1);
brakeSupport=zeros(numel(t),1);
forceError=0;
momentError=0;
for i=1:5
    columns=6*i-5:6*i;
    if i<=4
        frame=r.hubMotion(:,18*i-17:18*i);
        axle=frame(:,10:12);
        brakeSupport=brakeSupport+r.brakeTorques(:,i).*sum(axle.*frame(:,16:18),2);
        if i>=3
            shaftSupport=shaftSupport-r.nativeTorque(:,5+i).*sum(axle.*r.chassisMotion(:,16:18),2);
        end
    else
        frame=r.chassisMotion;
    end
    wrench=r.appliedWrenches(:,columns);
    command=r.requestedWrenches(:,columns);
    applied(:,i)=sum(wrench(:,1:3).*frame(:,4:6)+wrench(:,4:6).*frame(:,16:18),2);
    forceError=max(forceError,relativeImpulse(wrench(:,1:3),command(:,1:3),t));
    momentError=max(momentError,relativeImpulse(wrench(:,4:6),command(:,4:6),t));
end
result=array2table([t applied shaftSupport brakeSupport cumtrapz(t,sum(applied,2))], ...
    'VariableNames',{'Time_s','FL_W','FR_W','RL_W','RR_W','Chassis_W','ShaftSupport_W', ...
    'BrakeSupport_W','AppliedWork_J'});
end

function residual=relativeImpulse(applied,command,t)
difference=trapz(t,vecnorm(applied-command,2,2));
scale=trapz(t,vecnorm(command,2,2));
% 1 N*s or N*m*s is the normalization floor for near-zero channels.
residual=difference/max(1,scale);
end
