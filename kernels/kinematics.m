function k = kinematics(x,d,p)
% Per corner: yaw-frame horizontal velocity, bump, bump rate, Ackermann road-wheel angle.
k = zeros(4,5);
roll=x(4); pitch=x(5);
Rx = [1 0 0;0 cos(roll) -sin(roll);0 sin(roll) cos(roll)];
Ry = [cos(pitch) 0 sin(pitch);0 1 0;-sin(pitch) 0 cos(pitch)];
R = Ry*Rx;
long = [p.a;p.a;-p.b;-p.b];
lat = 0.5*[p.trackF;-p.trackF;p.trackR;-p.trackR];
steer = max(-p.maxSteer,min(p.maxSteer,d(3)));
curvature = tan(steer)/(p.a+p.b);
for i=1:4
    arm = [long(i);lat(i);p.radius-p.h];
    rotated = R*arm;
    vel = R*(x(7:9)+cross(x(10:12),arm));
    k(i,1:2) = vel(1:2).';
    k(i,3) = x(12+i) - (x(3)+rotated(3)-arm(3));
    k(i,4) = x(16+i)-vel(3);
    if i<=2
        k(i,5) = atan((p.a+p.b)*curvature/max(0.2,1-curvature*lat(i)));
    end
end
end
