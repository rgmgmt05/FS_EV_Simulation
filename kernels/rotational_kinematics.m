function kin = rotational_kinematics(x,p)
% Constraint of a symmetric mechanical bevel differential.
wc=0.5*(x(31)+x(32));
wi=wc*p.chainRatio;
kin=[wi*p.gearRatio;wi;wc;x(31)-x(32)];
end
