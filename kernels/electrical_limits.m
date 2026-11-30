function limits = electrical_limits(x,cfg,p)
% OCV, effective voltage, R0, discharge I, charge |I|, low and high DC power.
Voc=p.vocNom;
R0=0;
vEff=Voc;
if cfg(5)>1
    Voc=p.vocNom+p.vocSwing*(x(25)-0.5);
    vEff=Voc-x(26);
    R0=p.packR;
    if cfg(5)==3
        R0=R0*max(0.56,1+p.packTempR*(25-x(29)));
    end
end
imax=p.packImax*max(0,min(1,(x(25)-p.socMin)/0.025));
imin=p.packIregen*max(0,min(1,(p.socMax-x(25))/0.025));
if R0>0
    imax=min(imax,max(0,min((vEff-p.packVmin)/R0,0.49*vEff/R0)));
    imin=min(imin,max(0,(p.packVmax-vEff)/R0));
end
limits=[Voc;vEff;R0;imax;imin;-imin*(vEff+R0*imin);imax*(vEff-R0*imax)];
end
