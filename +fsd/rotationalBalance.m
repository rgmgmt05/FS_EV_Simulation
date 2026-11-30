function result = rotationalBalance(r,c,lossless)
% Independent checks use through-torque and motion probes in the native network.
w=r.nativeOmega; T=r.nativeTorque; t=r.time; p=c.p;
assert(size(w,2)==9 && size(T,2)==11,'Unexpected native probe dimensions.');
J=[p.motorJ 0 p.diffJ p.sideJ p.sideJ p.wheelJ p.wheelJ];
stored=0.5*((w(:,1:7).^2)*J.'+p.shaftK*sum(w(:,8:9).^2,2));
in=T(:,1).*w(:,1);
contact=sum(T(:,10:11).*w(:,6:7),2); % positive torque enters wheel from load source
gear=T(:,2).*w(:,1)-T(:,3).*w(:,2);
chain=T(:,3).*w(:,2)-T(:,4).*w(:,3);
diff=T(:,5).*w(:,3)-sum(T(:,6:7).*w(:,4:5),2);
damping=p.shaftC*double(~lossless)*sum((w(:,4:5)-w(:,6:7)).^2,2);
sinks=gear+chain+diff+damping;
residual=cumtrapz(t,in+contact-sinks) - (stored-stored(1));
work=cumtrapz(t,abs(in)+abs(contact));
limit=c.native.rotEnergyAbsolute+c.native.rotEnergyRelative*work(end);
assert(max(abs(residual))<limit, ...
    'Rotational energy residual %.5g J exceeds %.5g J.',max(abs(residual)),limit);
wheelImpulse=cumtrapz(t,T(:,8:9)+T(:,10:11));
wheelMomentum=p.wheelJ*(w(:,6:7)-w(1,6:7));
wheelError=max(abs(wheelImpulse-wheelMomentum),[],'all');
wheelLimit=0.15+0.005*max(abs(wheelImpulse),[],'all');
assert(wheelError<wheelLimit,'Wheel angular impulse residual %.5g N*m*s exceeds %.5g.',wheelError,wheelLimit);
expected=r.tires(:,15:16)-r.brakeTorques(:,3:4);
portError=trapz(t,sum(abs(T(:,10:11)-expected),2));
portScale=trapz(t,sum(abs(expected),2));
assert(portError<0.15+0.02*portScale, ...
    'Rear tire/brake boundary impulse mismatch %.5g N*m*s (scale %.5g).',portError,portScale);
assert(max(abs(r.driveTorques(:,1:2)),[],'all')==0,'Front traction torque is nonzero.');
assert(max(abs(w(:,1)-p.gearRatio*w(:,2)))<1e-3 && ...
    max(abs(w(:,2)-p.chainRatio*w(:,3)))<1e-3 && ...
    max(abs(w(:,3)-mean(w(:,4:5),2)))<1e-3,'Native gear, chain, or carrier constraint failed.');
if lossless
    assert(max(abs([gear chain diff]),[],'all')<c.native.boundaryPowerTolerance, ...
        'Lossless reference has significant measured internal loss.');
else
    for contribution=[gear chain diff damping]
        assert(trapz(t,contribution)>-max(2,0.001*work(end)), ...
            'A passive driveline element delivered net energy.');
    end
end
result=table(t,in,contact,gear,chain,diff,damping,stored,residual,work, ...
    'VariableNames',{'Time_s','Motor_W','ContactBrake_W','GearLoss_W','ChainLoss_W', ...
    'LSDLoss_W','ShaftDamping_W','Stored_J','Residual_J','BoundaryWork_J'});
end
