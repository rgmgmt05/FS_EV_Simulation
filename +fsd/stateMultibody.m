function x = stateMultibody(z,w,chassis,hubs,p)
% Read chassis and four hub motions from Multibody. Integrate only z.
R=reshape(chassis(7:15),3,3);
phi=atan2(R(3,2),R(3,3));
theta=atan2(-R(3,1),hypot(R(1,1),R(2,1)));
psi=atan2(R(2,1),R(1,1));
poses=reshape(hubs,18,4);
position=chassis(1:3)-[0;0;p.h];
x=[position;phi;theta;psi;R.'*chassis(4:6);R.'*chassis(16:18); ...
    poses(3,:).'-p.radius;poses(6,:).';z(1:2);w(6:7);z(3:8);w(4:5);w(8:9)];
end
