function [dx,obs] = body(x,tr,s,k,a,br,shaft,p)
% 6DOF rigid sprung body in body principal axes, world position and ZYX attitude.
mass=p.mass-2*p.muF-2*p.muR;
phi=x(4); theta=x(5); psi=x(6);
Rx=[1 0 0;0 cos(phi) -sin(phi);0 sin(phi) cos(phi)];
Ry=[cos(theta) 0 sin(theta);0 1 0;-sin(theta) 0 cos(theta)];
Rz=[cos(psi) -sin(psi) 0;sin(psi) cos(psi) 0;0 0 1];
R=Ry*Rx;
yawUnsprung=2*p.muF*(p.a^2+(p.trackF/2)^2)+2*p.muR*(p.b^2+(p.trackR/2)^2);
I=[p.Ixx 0 -p.Ixz;0 p.Iyy 0;-p.Ixz 0 p.Izz+yawUnsprung];
forces=[a(1);0;-a(2)] + R.'*[0;0;-mass*p.g];
moments=[0;a(3)-sum(shaft)+sum(br);0];
xx=[p.a;p.a;-p.b;-p.b];
yy=0.5*[p.trackF;-p.trackF;p.trackR;-p.trackR];
for i=1:4
    f = R.'*[tr(i,1);tr(i,2);s(i,1)];
    forces = forces+f;
    moments = moments + cross([xx(i);yy(i);p.radius-p.h+k(i,3)],f);
end
w=x(10:12);
velocity=x(7:9);
eulerDot=[1 sin(phi)*tan(theta) cos(phi)*tan(theta);0 cos(phi) -sin(phi); ...
    0 sin(phi)/cos(theta) cos(phi)/cos(theta)]*w;
acc=R.'*((R*forces)./[p.mass;p.mass;mass]);
dx=[Rz*R*velocity;eulerDot;acc-cross(w,velocity);I\(moments-cross(w,I*w))];
obs=[hypot(velocity(1),velocity(2));acc;x(12);x(4:6);x(3)];
end
