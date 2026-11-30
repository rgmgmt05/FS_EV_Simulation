function verify_full_tire_contact(folder)
% Test the actual Full native tire boundary without building a Full SLX.
% R2025b host execution is required to report a physical PASS.
arguments
    folder (1,1) string
end
if ~isfolder(folder), mkdir(folder); end
c=fsd.config("Acceleration");
p=c.p;
penetration=0.005;
velocity=5.0;
omegaRolling=velocity/p.radius;
rows=cell(0,4);
for variant=1:3
    cfg=c.variant;
    cfg(3)=variant;
    [x,hubs,d]=fixture(p,penetration,0,0,0);
    [tr,~,w]=fsd.nativeTires(x,hubs,d,cfg,p,c.tireMap);
    expected=p.tireK*penetration;
    assert(max(abs(tr(:,3)-expected))<1e-6, ...
        'Static Full tire penetration does not produce expected normal force.');
    assert(max(abs(tr(:,[1 2 4])),[],'all')<1e-8, ...
        'Static contact creates parasitic tangential force or torque.');
    rows(end+1,:)={variant,"static",max(abs(tr(:,3)-expected)),0}; %#ok<AGROW>

    [x,hubs,d]=fixture(p,-0.02,velocity,20,0);
    [tr,~,w]=fsd.nativeTires(x,hubs,d,cfg,p,c.tireMap);
    assert(max(abs(tr(:,1:4)),[],'all')==0 && max(abs(w))==0, ...
        'Airborne tire produced a contact force or moment.');
    rows(end+1,:)={variant,"airborne",max(abs(w)),0}; %#ok<AGROW>

    [x,hubs,d]=fixture(p,penetration,velocity,omegaRolling,0);
    [roll,~,rollW]=fsd.nativeTires(x,hubs,d,cfg,p,c.tireMap);
    assert(max(abs(roll(:,1:2)),[],'all')<1e-8 && all(roll(:,4)<0), ...
        'Pure rolling tire has incorrect traction or rolling resistance sign.');
    assert(all(roll(:,4).*omegaRolling<0), ...
        'Rolling resistance generates positive spin power.');
    rows(end+1,:)={variant,"pure-roll",max(abs(roll(:,1:2)),[],'all'),0}; %#ok<AGROW>

    [x,hubs,d]=fixture(p,penetration,velocity,omegaRolling+8,0);
    [drive,~,driveW]=fsd.nativeTires(x,hubs,d,cfg,p,c.tireMap);
    assert(all(drive(:,1)>0) && all(drive(:,4)<0), ...
        'Positive tire slip has incorrect traction or spin reaction.');
    [x,hubs,d]=fixture(p,penetration,velocity,omegaRolling-8,0);
    [brake,~,brakeW]=fsd.nativeTires(x,hubs,d,cfg,p,c.tireMap);
    assert(all(brake(:,1)<0) && all(brake(:,4)>0), ...
        'Negative tire slip has incorrect traction or spin reaction.');
    rows(end+1,:)={variant,"slip-sign",min(drive(:,1)),max(brake(:,1))}; %#ok<AGROW>

    % Rotating both the physical frame and body heading must rotate the
    % world wrench without changing the body-frame slip/normal response.
    yaw=0.43;
    [x,turnedHubs,d]=fixture(p,penetration,velocity,omegaRolling+8,yaw);
    [turned,~,turnedW]=fsd.nativeTires(x,turnedHubs,d,cfg,p,c.tireMap);
    Rz=[cos(yaw) -sin(yaw) 0;sin(yaw) cos(yaw) 0;0 0 1];
    forceError=0;
    momentError=0;
    for i=1:4
        one=driveW(6*i-5:6*i);
        two=turnedW(6*i-5:6*i);
        forceError=max(forceError,norm(two(1:3)-Rz*one(1:3)));
        momentError=max(momentError,norm(two(4:6)-Rz*one(4:6)));
    end
    assert(forceError<1e-8 && momentError<1e-8 && ...
        max(abs(turned(:)-drive(:)))<1e-8, ...
        'Native Full tire is not yaw-covariant.');
    rows(end+1,:)={variant,"yaw-rotation",forceError,momentError}; %#ok<AGROW>

    % Native contact wrench and separate wheel-spin coordinate must
    % transfer equal instantaneous work at the contact patch.
    [x,hubs,d]=fixture(p,penetration,velocity,omegaRolling+8,0);
    [tr,~,w]=fsd.nativeTires(x,hubs,d,cfg,p,c.tireMap);
    raw=struct;
    raw.time=[0;0.01];
    raw.hubMotion=repmat(hubs.',2,1);
    raw.nativeWrench=repmat(w.',2,1);
    raw.states=repmat(x.',2,1);
    raw.tires=repmat(reshape(tr,1,[]),2,1);
    [split,patch]=fsd.contactPower(raw,c);
    powerError=max(abs(split-patch),[],'all');
    assert(powerError<1e-6*(1+max(abs(patch),[],'all')), ...
        'Full tire wrench and wheel-spin power are not conjugate.');
    rows(end+1,:)={variant,"contact-power",powerError,0}; %#ok<AGROW>

    % Negative control: an unmatched extra axial wheel torque must break
    % the independent contact-patch/split-coordinate power identity.
    broken=raw;
    broken.nativeWrench(:,5)=broken.nativeWrench(:,5)+1;
    [badSplit,badPatch]=fsd.contactPower(broken,c);
    badError=max(abs(badSplit-badPatch),[],'all');
    assert(badError>1,'Axial moment duplication escaped the power audit.');
    rows(end+1,:)={variant,"axial-torque-negative-control",badError,0}; %#ok<AGROW>
end
result=cell2table(rows,'VariableNames',{'TireVariant','Case','AbsoluteError','AuxiliaryValue'});
writetable(result,fullfile(folder,'native-contact-physics.csv'));
fprintf('PASS: Full native contact fixture %d checks across 3 tire variants.\n',height(result));
end

function [x,hubs,d]=fixture(p,penetration,forwardSpeed,wheelSpeed,yaw)
x=zeros(34,1);
x(6)=yaw;
x(21:24)=wheelSpeed;
d=fsd.nativeDriver(0,1);
Rz=[cos(yaw) -sin(yaw) 0;sin(yaw) cos(yaw) 0;0 0 1];
packets=zeros(18,4);
for i=1:4
    packets(1:3,i)=[0;0;p.radius-penetration];
    packets(4:6,i)=Rz*[forwardSpeed;0;0];
    packets(7:15,i)=Rz(:);
end
hubs=packets(:);
end
