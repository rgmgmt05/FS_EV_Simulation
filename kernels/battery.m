function [dx,b] = battery(x,m,d,limits,cfg,p)
% Five states, SOC, polarization voltage, motor temperature, inverter temperature,
% battery temperature, then integrated terminal energy.
voc=limits(1); vEff=limits(2); r=limits(3);
pdc=m(4);
if r==0
    I=pdc/max(1,vEff);
else
    I=2*pdc/(vEff+sqrt(max(0,vEff*vEff-4*r*pdc)));
end
I=max(-limits(5),min(limits(4),I));
v=vEff-r*I;
polar=0; pPolar=0; pStored=0;
if cfg(5)>1
    polar=(p.packRP*I-x(26))/p.packTau;
    pPolar=x(26)^2/p.packRP;
    pStored=p.packTau/p.packRP*x(26)*polar;
end
heat=r*I^2+pPolar;
ambient=d(14);
thermalPack=(heat-p.coolPack*(x(29)-ambient))/p.thermalPack;
dx=[-I/(3600*p.capacity);polar;
    (m(5)-p.coolMotor*(x(27)-ambient))/p.thermalMotor;
    (m(6)-p.coolInv*(x(28)-ambient))/p.thermalInv;thermalPack;v*I];
b=[x(25);v;I;v*I;heat;x(27:29);voc*I;pStored;pdc;x(30)];
end
