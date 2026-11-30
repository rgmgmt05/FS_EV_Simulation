function [dx,obs] = differential(x,c,kin,shaft,cfg,p)
% Carrier torque enters a 2-DOF bevel differential. Cross torque acts on both sun gears.
dw=x(31)-x(32);
if cfg(1)==1
    lock=max(-p.lsdCap,min(p.lsdCap,p.lsdVisc*dw));
elseif cfg(1)==2
    ramp=p.lsdDrive;
    if c(1)*kin(3)<0, ramp=p.lsdCoast; end
    lock=(p.lsdPre+ramp*abs(c(1)))*tanh(dw/p.lsdSmooth);
else
    % An idealized gear LSD, bounded by drive torque and low-side reaction.
    available=max(0,0.5*abs(c(1)));
    bias=(p.lsdTBR-1)/(p.lsdTBR+1);
    reaction=min(abs(shaft(1)),abs(shaft(2)));
    lock=min(bias*available,0.5*(p.lsdTBR-1)*reaction)*tanh(dw/p.lsdSmooth);
end
out=0.5*c(1)*[1;1]+[-lock;lock];
Jref=p.motorJ*(p.gearRatio*p.chainRatio)^2+p.diffJ;
J=p.sideJ*eye(2)+0.25*Jref*ones(2);
acc=J\(out-shaft);
dx=[acc;x(31:32)-x(23:24)];
obs=[x(31:32);dw;lock;lock*dw;out;shaft];
end
