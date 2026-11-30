function [splitWork,patchWork] = contactPower(r,c)
% Compare split-coordinate power to power at the observed contact patch.
count=numel(r.time);
splitWork=zeros(count,4);
patchWork=splitWork;
for i=1:4
    frame=r.hubMotion(:,18*i-17:18*i);
    wrench=r.nativeWrench(:,6*i-5:6*i);
    force=wrench(:,1:3);
    moment=wrench(:,4:6);
    axle=frame(:,10:12);
    axialMoment=sum(moment.*axle,2);
    transverseMoment=moment-axle.*axialMoment;
    angular=frame(:,16:18);
    wheelOmega=r.states(:,20+i);
    wheelAngular=angular+axle.*(wheelOmega-sum(angular.*axle,2));
    normalProjection=[0 0 1]-axle.*axle(:,3);
    offset=-c.p.radius*normalProjection./max(vecnorm(normalProjection,2,2),1e-6);
    patchVelocity=frame(:,4:6)+cross(wheelAngular,offset,2);
    rolling=-c.p.crr*c.p.radius*r.tires(:,8+i).*tanh(wheelOmega/2);
    splitWork(:,i)=sum(force.*frame(:,4:6)+transverseMoment.*angular,2)+axialMoment.*wheelOmega;
    patchWork(:,i)=sum(force.*patchVelocity,2)+rolling.*wheelOmega;
end
end
