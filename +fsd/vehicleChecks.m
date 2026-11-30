function vehicleChecks(r,c,name)
x=r.states; t=r.time; w=r.nativeOmega; T=r.nativeTorque;
normal=r.tires(:,9:12);
assert(all(normal>=0,'all'),'Unilateral contact generated tension.');
assert(max(abs(x(:,4:5)),[],'all')<0.65,'Unphysical chassis tilt.');
assert(max(x(:,7))<90 && min(x(:,25))>c.p.socMin,'Vehicle or battery out of range.');
if name=="Zero_Motor", return; end
switch c.scenario
    case "Acceleration"
        assert(x(end,1)-x(1,1)>0.5 && x(end,7)>1 && trapz(t,T(:,1).*w(:,1))>20, ...
            'Acceleration failed to move the vehicle from motor work.');
        assert(max(abs(w(:,4)-w(:,5)))<0.5,'Symmetric acceleration created differential slip.');
        assert(max(abs(x(:,12)))<0.08,'Symmetric acceleration created yaw.');
    case "Braking"
        assert(trapz(t,min(T(:,1).*w(:,1),0))<-10 && x(end,7)<x(1,7)-1, ...
            'Measured driveline did not regenerate and decelerate.');
    case "Coast"
        assert(max(abs(T(:,1)))<0.1 && x(end,7)<x(1,7)-0.05, ...
            'Coast supplied motor torque or did not slow.');
    case "SplitMu"
        rearSlip=r.tires(:,19:20);
        assert(max(abs(rearSlip(:,1)-rearSlip(:,2)))>0.01,'No independent rear response to asymmetric contact.');
        assert(max(abs(T(:,8)-T(:,9)))>2,'No measured halfshaft reaction asymmetry.');
    case "StepSteer"
        assert(max(abs(x(:,12)))>0.05,'Steering did not yaw the car.');
    case "Circle"
        assert(mean(x(t>2,12))>0.05,'Circle maneuver did not turn left.');
    case "Skidpad"
        assert(max(x(:,12))>0.05 && min(x(:,12))<-0.05,'Skidpad failed to turn both directions.');
    case "Endurance"
        assert(rms(x(:,7)-r.environment(:,4))<4,'Excessive speed tracking error on the controller bench.');
    case "Bump"
        assert(max(abs(x(:,4)))>0.002,'Asymmetric road bump did not produce body roll.');
end
end
