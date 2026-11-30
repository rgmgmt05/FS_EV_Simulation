function m = motor(request,kin,limits,cfg,p,motorMap)
% One averaged motor and inverter. Positive DC power is drawn from the pack.
w=kin(1);
mode=cfg(2);
efficiency=zeros(1,4);
if mode==2
    [lo,weight]=fs_lookup_interval(motorMap(:,1),min(motorMap(end,1),abs(w)));
    efficiency=motorMap(lo,2:5)+weight*(motorMap(lo+1,2:5)-motorMap(lo,2:5));
end
[pdc,lm,li]=electrical(request,w,mode,p,efficiency);
T=request;
if pdc>limits(7) || pdc<limits(6)
    lo=0; hi=1;
    for i=1:18
        alpha=(lo+hi)/2;
        [candidate,~,~]=electrical(alpha*request,w,mode,p,efficiency);
        if candidate>=limits(6) && candidate<=limits(7), lo=alpha; else, hi=alpha; end
    end
    T=lo*request;
    [pdc,lm,li]=electrical(T,w,mode,p,efficiency);
end
% At pack cutoff the inverter and auxiliaries are disconnected.
if pdc>limits(7)+1e-7 || limits(7)<p.auxW
    T=0; pdc=0; lm=0; li=0;
end
m=[T;w;T*w;pdc;lm;li];
end
function [pdc,lm,li]=electrical(T,w,mode,p,efficiency)
shaft=T*w;
if mode==1
    eff=p.motorEta;
elseif mode==2
    [lo,weight]=fs_lookup_interval([0 25 55 110],min(110,abs(T)));
    eff=efficiency(lo)+weight*(efficiency(lo+1)-efficiency(lo));
else
    eff=1;
end
lm=abs(shaft)*(1-eff);
if shaft>=0, lm=lm/eff; end
if mode==2
    lm=lm+p.motorIdle;
elseif mode==3
    lm=p.motorIdle+p.copper*T*T+p.iron*w*w;
end
ac=shaft+lm;
li=abs(ac)*(1-p.inverterEta);
if ac>=0, li=li/p.inverterEta; end
pdc=ac+li+p.auxW;
end
