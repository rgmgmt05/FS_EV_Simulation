function audit=liteDrivelineBalance(r,p)
% Independent control volume from chain output through both shafts and wheels.
% Energy in J, angular momentum in N m s, boundary and loss powers in W.
sun=r.states(:,31:32);
carrier=mean(sun,2);
wheel=r.states(:,21:24);
twist=r.states(:,33:34);
reflected=p.diffJ+p.motorJ*(p.gearRatio*p.chainRatio)^2;
energy=0.5*(reflected*carrier.^2+p.sideJ*sum(sun.^2,2)+ ...
    p.shaftK*sum(twist.^2,2)+p.wheelJ*sum(wheel.^2,2));
momentum=reflected*carrier+p.sideJ*sum(sun,2)+p.wheelJ*sum(wheel,2);
groundAndBrakes=r.tires(:,13:16)-r.brakeTorques;
audit.chainPower=r.chain(:,1).*carrier;
audit.externalWheelPower=sum(groundAndBrakes.*wheel,2);
audit.clutchLoss=r.differential(:,4).*(sun(:,1)-sun(:,2));
audit.shaftLoss=p.shaftC*sum((sun-wheel(:,3:4)).^2,2);
net=audit.chainPower+audit.externalWheelPower-audit.clutchLoss-audit.shaftLoss;
audit.workResidual=cumtrapz(r.time,net)-(energy-energy(1));
netTorque=r.chain(:,1)+sum(groundAndBrakes,2);
audit.momentumResidual=cumtrapz(r.time,netTorque)-(momentum-momentum(1));
audit.maxAbsWork=max(abs(audit.workResidual));
audit.maxAbsMomentum=max(abs(audit.momentumResidual));
end
