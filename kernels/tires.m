function tr = tires(x,k,s,d,cfg,p,tireMap)
% Per corner: yaw-frame Fx/Fy, normal force, tire torque, kappa, slip angle.
tr=zeros(4,6);
mu=[p.muF;p.muF;p.muR;p.muR];
sprung=p.mass-sum(mu);
fz0=mu*p.g+sprung*p.g/(2*(p.a+p.b))*[p.b;p.b;p.a;p.a];
for i=1:4
    fz=max(0,fz0(i)+p.tireK*(d(i+8)-x(12+i))-p.tireC*x(16+i));
    steer=k(i,5)+s(i,3);
    ct=cos(steer); st=sin(steer);
    vx=ct*k(i,1)+st*k(i,2); vy=-st*k(i,1)+ct*k(i,2);
    omega=x(20+i);
    kappa=(p.radius*omega-vx)/max(p.slipSpeed,max(abs(vx),abs(p.radius*omega)));
    alpha=atan2(vy,max(p.slipSpeed,abs(vx)));
    gain=max(fz/p.tireRef,1e-6)^(-p.tireLoadExp)*max(d(4+i),0);
    limX=p.tireMuX*fz*gain; limY=p.tireMuY*fz*gain;
    cX=p.Cx*fz/p.tireRef; cY=p.Cy*fz/p.tireRef;
    camber=x(4)+s(i,2);
    camberForce=-p.Cgamma*camber*fz/p.tireRef;
    if cfg(3)==1
        fx=cX*kappa; fy=-cY*alpha+camberForce;
    elseif cfg(3)==2
        fx=limX*tanh(cX*kappa/max(1,limX));
        fy=-limY*tanh(cY*alpha/max(1,limY))+camberForce;
    else
        [ix,wx]=fs_lookup_interval(tireMap(:,1),min(abs(kappa),tireMap(end,1)));
        [iy,wy]=fs_lookup_interval(tireMap(:,3),min(abs(alpha),tireMap(end,3)));
        gx=tireMap(ix,2)+wx*(tireMap(ix+1,2)-tireMap(ix,2));
        gy=tireMap(iy,4)+wy*(tireMap(iy+1,4)-tireMap(iy,4));
        fx=limX*sign(kappa)*gx;
        fy=-limY*sign(alpha)*gy+camberForce;
    end
    ellipse=max(1,hypot(fx/max(limX,1e-5),fy/max(limY,1e-5)));
    fx=fx/ellipse; fy=fy/ellipse;
    if limX<=0 || limY<=0, fx=0; fy=0; end
    resist=p.crr*fz*p.radius*tanh(omega/2);
    tr(i,:)=[ct*fx-st*fy,st*fx+ct*fy,fz,-p.radius*fx-resist,kappa,alpha];
end
end
