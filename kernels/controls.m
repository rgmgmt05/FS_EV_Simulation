function [request,brakeDemand] = controls(x,d,kin,p)
speed=x(7);
th=d(1); brakeDemand=d(2);
if d(4)>=0
    e=d(4)-speed;
    th=max(th,max(0,min(1,0.24*e+0.035)));
    brakeDemand=max(brakeDemand,min(0.65,max(0,-0.20*e)));
end
if brakeDemand>0.01, th=0; end
derate=min([(p.hotMotor+p.derateSpan-x(27)),(p.hotInv+p.derateSpan-x(28)),...
    (p.hotPack+p.derateSpan-x(29))])/p.derateSpan;
derate=max(0,min(1,derate));
lowSOC=max(0,min(1,(x(25)-p.socMin)/0.04));
highSOC=max(0,min(1,(p.socMax-x(25))/0.04));
rpmLimit=max(0,min(1,(p.motorW-abs(kin(1)))/(0.12*p.motorW)));
tDrive=min(th*p.torqueMax,p.motorP/max(20,abs(kin(1))))*derate*lowSOC*rpmLimit;
tRegen=min(min(1,brakeDemand*1.5)*p.regenMax,p.regenP/max(20,abs(kin(1))))*derate*highSOC;
tRegen=tRegen*max(0,min(1,(abs(speed)-1.4)/3.2));
request=tDrive-tanh(kin(1)/12)*tRegen;
end
