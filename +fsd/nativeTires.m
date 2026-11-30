function [tr,k,wrench] = nativeTires(x,hubs,d,cfg,p,tireMap)
% Reuse the provisional tire law with observed native contact kinematics.
% Export world-frame [force; moment] at each hub and its axle-conjugate torque.
frames=reshape(hubs,18,4);
yaw=x(6);
Rz=[cos(yaw) -sin(yaw) 0;sin(yaw) cos(yaw) 0;0 0 1];
mu=[p.muF;p.muF;p.muR;p.muR];
fz0=mu*p.g+(p.mass-sum(mu))*p.g/(2*(p.a+p.b))*[p.b;p.b;p.a;p.a];
k=zeros(4,6);
s=zeros(4,3);
virtual=x;
wrench=zeros(24,1);
up=[0;0;1];
offsets=zeros(3,4);
axes=zeros(3,4);
for i=1:4
    R=reshape(frames(7:15,i),3,3);
    axis=R(:,2);
    axes(:,i)=axis;
    vertical=up-axis*dot(axis,up);
    offset=-p.radius*vertical/max(norm(vertical),1e-6);
    offsets(:,i)=offset;
    forward=-cross(axis,offset)/p.radius;
    planar=Rz.'*forward;
    k(i,5)=atan2(planar(2),planar(1));
    k(i,6)=-asin(max(-1,min(1,axis(3))));
    s(i,2)=-k(i,6)-x(4);
    uprightOmega=frames(16:18,i);
    % The scalar wheel speed is the absolute axial component.
    atPatch=frames(4:6,i)+cross(uprightOmega-axis*dot(axis,uprightOmega),offset);
    local=Rz.'*atPatch;
    k(i,1:2)=local(1:2).';
    gap=frames(3,i)+offset(3)-d(8+i);
    relV=atPatch(3)-d(14+i);
    k(i,3)=-gap;
    k(i,4)=-relV;
    % Remove the reduced model's preload offset. Enforce unilateral gap closure.
    virtual(12+i)=d(8+i)+fz0(i)/p.tireK+min(0,gap);
    virtual(16+i)=relV*double(gap<0);
end
tr=tires(virtual,k,s,d,cfg,p,tireMap);
for i=1:4
    if k(i,3)<=0
        tr(i,1:4)=0;
    end
    force=Rz*tr(i,1:3).';
    omega=x(20+i);
    rolling=-p.crr*tr(i,3)*p.radius*tanh(omega/2);
    moment=cross(offsets(:,i),force)+rolling*axes(:,i);
    tr(i,4)=dot(moment,axes(:,i));
    wrench(6*i-5:6*i)=[force;moment];
end
end
