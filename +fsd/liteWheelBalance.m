function report=liteWheelBalance(r,p)
% Signed impulses and work of four spinning wheels, from sampled boundaries.
% Positive brake torque opposes positive wheel speed in the plant.
% Compare cumulative integrals with independently observed momentum/energy.
speed=r.states(:,21:24);
t=r.time(:);
shaft=[zeros(numel(t),2),r.shaftTorques];
contact=r.tires(:,13:16);
torque=shaft+contact-r.brakeTorques;
impulse=cumtrapz(t,torque);
work=cumtrapz(t,torque.*speed);
angularMomentum=p.wheelJ*(speed-speed(1,:));
kineticEnergy=0.5*p.wheelJ*(speed.^2-speed(1,:).^2);
report.impulseResidual=impulse-angularMomentum;
report.workResidual=work-kineticEnergy;
report.frontDrivePeak=max(max(abs(r.driveTorques(:,1:2))));
report.peakImpulse=max(abs(report.impulseResidual));
report.peakWork=max(abs(report.workResidual));
end
