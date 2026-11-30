function s = suspension(k,cfg,p,knc)
% Per corner: suspension force, relative camber, toe, damper travel, motion ratio.
s=zeros(4,5);
mass=p.mass-2*p.muF-2*p.muR;
static = mass*p.g/(2*(p.a+p.b))*[p.b;p.b;p.a;p.a];
for i=1:4
    if i<=2
        mr0=p.mrF; cs=p.camberF; ts=p.toeF; rate=p.springF; damper=p.damperF;
        arb=p.arbF; c=2;
    else
        mr0=p.mrR; cs=p.camberR; ts=p.toeR; rate=p.springR; damper=p.damperR;
        arb=p.arbR; c=6;
    end
    z=k(i,3); dz=k(i,4);
    if cfg(4)==1
        cam=cs*z; toe=ts*z; travel=mr0*z; mr=mr0;
    else
        q=max(knc(1,1),min(knc(end,1),z));
        cam=interp1(knc(:,1),knc(:,c),q);
        toe=interp1(knc(:,1),knc(:,c+1),q);
        mr=interp1(knc(:,1),knc(:,c+3),q);
        travel=interp1(knc(:,1),knc(:,c+2),q)+mr*(z-q);
        mr0=interp1(knc(:,1),knc(:,c+3),0);
    end
    opposite=i+1; if mod(i,2)==0, opposite=i-1; end
    force=(static(i)/mr0+rate*travel+damper*mr*dz)*mr;
    force=force+arb*(z-k(opposite,3))+p.stopRate*(max(z-p.bumpLimit,0)+min(z+p.droopLimit,0));
    side=1-2*double(mod(i,2)==0);
    s(i,:)=[force,side*cam,side*toe,travel,mr];
end
end
