function test_full_core_octave()
% Execute actual portable +fsd Full contact/spin/body kernel source on Octave.
% This does not compile Simscape Multibody or validate R2025b block masks.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root);
addpath(fullfile(root,'kernels'));
p=loadParameters(fullfile(root,'config','parameters.csv'));
tireMap=[0 0 0 0;0.05 0.45 0.05 0.45;0.25 0.95 0.25 0.95;1 1 1 1];
cfg=[2 2 1 2 3];
count=0;
Fz=nominalLoads(p);
for variant=1:3
    cfg(3)=variant;
    [h,ch,d,z,w]=setup(p,Fz,0,0);
    [tr,k,contact,loads,x]=runKernels(h,ch,d,z,w,p,cfg,tireMap);
    near(tr(:,3),Fz,1e-7,'nominal static load');
    near(tr(:,1:2),zeros(4,2),1e-9,'spurious static traction');
    near(tr(:,4),zeros(4,1),1e-9,'spurious static rolling moment');
    near(sum(loads(3,1:4)),p.mass*p.g,1e-7,'total weight support');
    near(x(1:3),zeros(3,1),1e-12,'chassis reduced origin');
    count=count+1;

    % Physical contact must disappear on an airborne hub.
    for i=1:4
        lifted=h;
        lifted(3,i)=p.radius+0.02;
        [t2,~,w2,L2]=runKernels(lifted,ch,d,z,w,p,cfg,tireMap);
        near(t2(i,1:4),zeros(1,4),1e-10,'airborne tire');
        near(w2(6*i-5:6*i),zeros(6,1),1e-10,'airborne wrench');
        near(L2(1:3,i),zeros(3,1),1e-10,'airborne hub force');
        near(t2(setdiff(1:4,i),3),Fz(setdiff(1:4,i)),1e-7,'unrelated tire contact');
        count=count+1;
    end

    % A 2-mm rising road bump increases only that corner's contact load.
    for i=1:4
        bumped=d;
        bumped(8+i)=0.002;
        [t2,~,~,L2]=runKernels(h,ch,bumped,z,w,p,cfg,tireMap);
        desired=Fz;
        desired(i)=desired(i)+p.tireK*0.002;
        near(t2(:,3),desired,1e-7,'road-bump contact increment');
        near(L2(3,1:4).',desired,1e-7,'transmitted upright force');
        count=count+1;
    end

    % Wheel spin is a separate coordinate; positive slip creates drive
    % force and a reaction torque that opposes wheel angular momentum.
    u=5.0;
    [h,ch,d,z,w]=setup(p,Fz,u,u/p.radius);
    [rolling,~,~,~,~]=runKernels(h,ch,d,z,w,p,cfg,tireMap);
    near(rolling(:,1:2),zeros(4,2),1e-8,'pure rolling slip');
    if ~all(rolling(:,4)<0), error('rolling resistance sign'); end
    z(1:2)=u/p.radius+8;
    w(6:7)=u/p.radius+8;
    [drive,~,wd,~,xd]=runKernels(h,ch,d,z,w,p,cfg,tireMap);
    if ~all(drive(:,1)>0) || ~all(drive(:,4)<0)
        error('positive slip traction/spin torque sign');
    end
    z(1:2)=u/p.radius-8;
    w(6:7)=u/p.radius-8;
    [braking,~,~,~,~]=runKernels(h,ch,d,z,w,p,cfg,tireMap);
    if ~all(braking(:,1)<0) || ~all(braking(:,4)>0)
        error('negative slip traction/spin torque sign');
    end
    % Actual native front-spin kernel: Fx torque minus brake torque.
    brakeTorque=[3;4;0;0];
    spin=fsd.frontSpin(drive,brakeTorque,p);
    near(spin,(drive(1:2,4)-brakeTorque(1:2))/p.wheelJ,1e-10,'front spin owner');
    count=count+1;

    % Actual native contact-power implementation (upright + axial spin).
    raw.time=[0;0.01];
    raw.hubMotion=repmat(h(:).',2,1);
    raw.nativeWrench=repmat(wd(:).',2,1);
    raw.tires=repmat(drive(:).',2,1);
    raw.states=repmat(xd(:).',2,1);
    c.p=p;
    [split,patch]=fsd.contactPower(raw,c);
    near(split,patch,1e-7,'physical contact power identity');
    % Negative control: silently duplicating an axial moment must break it.
    bad=raw;
    bad.nativeWrench(:,5)=bad.nativeWrench(:,5)+100;
    [badSplit,badPatch]=fsd.contactPower(bad,c);
    if max(abs(badSplit(:)-badPatch(:)))<100
        error('duplicate axial torque escaped contact work oracle');
    end
    count=count+1;

    % A yaw rotation is a passive coordinate change. Rotate the wheel
    % motion/pose with the chassis and require covariance of all wrenches.
    yaw=0.31;
    [turned,chTurned,dTurned,zTurned,wTurned]=setup(p,Fz,u,u/p.radius+8);
    Rz=[cos(yaw) -sin(yaw) 0;sin(yaw) cos(yaw) 0;0 0 1];
    for i=1:4
        turned(1:3,i)=Rz*turned(1:3,i);
        turned(4:6,i)=Rz*turned(4:6,i);
        turned(7:15,i)=Rz(:);
    end
    chTurned(7:15)=Rz(:);
    [rot,~,wr,~,xr]=runKernels(turned,chTurned,dTurned,zTurned,wTurned,p,cfg,tireMap);
    near(rot,drive,1e-7,'yaw invariant local tire states');
    near(xr(6),yaw,1e-12,'chassis yaw observation');
    for i=1:4
        idx=6*i-5:6*i;
        near(wr(idx(1:3)),Rz*wd(idx(1:3)),1e-7,'world force rotation');
        near(wr(idx(4:6)),Rz*wd(idx(4:6)),1e-7,'world moment rotation');
    end
    count=count+1;
end

% Independent physical body moment bookkeeping with nonzero rear
% shaft, brake and contact torque: the wheel-spin and chassis reactions
% sum to the original contact wrench (apart from specified aero).
[h,ch,d,z,w]=setup(p,Fz,5,5/p.radius+8);
cfg(3)=2;
[tr,~,contact,~,~]=runKernels(h,ch,d,z,w,p,cfg,tireMap);
brake=[2.3;7.1;5.2;4.6];
shaft=[3.4;-6.7];
body=reshape(fsd.bodyLoads(contact,h(:),brake,shaft,[0;0;0],ch),6,5);
wheelMoment=zeros(3,1);
for i=1:4
    axis=h(10:12,i);
    spinTorque=dot(contact(6*i-2:6*i),axis)-brake(i);
    if i>2,spinTorque=spinTorque+shaft(i-2);end
    wheelMoment=wheelMoment+axis*spinTorque;
end
original=reshape(contact,6,4);
near(sum(body(4:6,:),2)+wheelMoment,sum(original(4:6,:),2),1e-8,'total axial moment cancellation');
count=count+1;

fprintf('PASS: %d native Full physics kernel cases across 3 tire variants on GNU Octave.\n',count);
fprintf('Scope: portable +fsd MATLAB source executed; Simscape and Full SLX NOT RUN.\n');
end

function p=loadParameters(path)
fid=fopen(path,'r');
if fid<0,error('cannot load parameter file');end
cleanup=onCleanup(@() fclose(fid));
fgetl(fid);
p=struct();
while true
    line=fgetl(fid);
    if ~ischar(line),break;end
    comma=find(line==',');
    if numel(comma)<2,continue;end
    key=strtrim(line(1:comma(1)-1));
    value=str2double(line(comma(1)+1:comma(2)-1));
    if ~isfinite(value),error('parameter NaN');end
    p.(key)=value;
end
end

function Fz=nominalLoads(p)
sprung=p.mass-2*(p.muF+p.muR);
front=p.muF*p.g+sprung*p.g*p.b/(2*(p.a+p.b));
rear=p.muR*p.g+sprung*p.g*p.a/(2*(p.a+p.b));
Fz=[front;front;rear;rear];
end

function [h,ch,d,z,w]=setup(p,Fz,u,omega)
h=zeros(18,4);
R=eye(3);
a=[p.a;p.a;-p.b;-p.b];
b=[p.trackF/2;-p.trackF/2;p.trackR/2;-p.trackR/2];
for i=1:4
    h(1:3,i)=[a(i);b(i);p.radius-Fz(i)/p.tireK];
    h(4:6,i)=[u;0;0];
    h(7:15,i)=R(:);
end
ch=[0;0;p.h;zeros(3,1);R(:);zeros(3,1)];
d=[0;0;0;-1;ones(4,1);zeros(4,1);0;25;zeros(4,1)];
z=zeros(8,1);
w=zeros(9,1);
z(1:2)=omega;
w(6:7)=omega;
end

function [tr,k,wrench,loads,x]=runKernels(h,ch,d,z,w,p,cfg,tireMap)
x=fsd.stateMultibody(z,w,ch,h(:),p);
[tr,k,wrench]=fsd.nativeTires(x,h(:),d,cfg,p,tireMap);
loads=reshape(fsd.bodyLoads(wrench,h(:),zeros(4,1),zeros(2,1),zeros(3,1),ch),6,5);
end

function near(actual,expected,tolerance,context)
if numel(actual)~=numel(expected)
    error('shape mismatch: %s',context);
end
difference=abs(actual(:)-expected(:));
if any(~isfinite(difference)) || any(difference>tolerance)
    error('FAILED %s: max error %.12g, threshold %.12g',context,max(difference),tolerance);
end
end
