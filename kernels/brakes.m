function br = brakes(x,demand,c,p)
% Mechanical four-wheel braking complements achieved regenerative torque.
capacity=p.brakeMax*demand;
forward=tanh(x(7)/0.4);
credit=min((1-p.brakeFront)*capacity,max(0,-c(1)*forward));
f=capacity*p.brakeFront/2;
r=((1-p.brakeFront)*capacity-credit)/2;
br=[f;f;r;r].*tanh(x(21:24)/p.brakeVel);
end
