function br = brakeBlend(x,demand,m,p)
% Feedforward regen credit derived from available electromagnetic torque.
% Wheel actuation receives the result as a physical load, not as drive torque.
capacity=p.brakeMax*demand;
forward=tanh(x(7)/0.4);
regen=max(0,-m(1)*p.gearRatio*p.chainRatio*forward);
credit=min((1-p.brakeFront)*capacity,regen);
front=capacity*p.brakeFront/2;
rear=((1-p.brakeFront)*capacity-credit)/2;
br=[front;front;rear;rear].*tanh(x(21:24)/p.brakeVel);
end
