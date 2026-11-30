function result = initialState(r,c)
% Compare the measured start to the kinematic targets implied by vehicle speed.
p=c.p;
u=c.initial(7);
wheel=u/p.radius;
expected=[wheel*p.chainRatio*p.gearRatio wheel*p.chainRatio repmat(wheel,1,5) 0 0 ...
    u wheel wheel 0.5*p.motorJ*(wheel*p.chainRatio*p.gearRatio)^2];
measured=[r.nativeOmega(1,:) r.states(1,[7 21 22]) 0.5*p.motorJ*r.nativeOmega(1,1)^2];
keys=["Rotor" "GearOutput" "Carrier" "RL_Sun" "RR_Sun" "RL_Wheel" "RR_Wheel" ...
    "RL_Twist" "RR_Twist" "VehicleSpeed" "FL_Wheel" "FR_Wheel" "RotorEnergy"];
units=[repmat("rad/s",1,7) "rad" "rad" "m/s" "rad/s" "rad/s" "J"];
tol=[repmat(0.05,1,7) 1e-5 1e-5 0.005 0.05 0.05 0.5];
result=table(keys.',units.',expected.',measured.',abs(measured-expected).',tol.', ...
    'VariableNames',{'Quantity','Unit','Expected','Measured','AbsoluteError','Tolerance'});
end
