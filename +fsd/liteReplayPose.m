function pose=liteReplayPose(r,p,j)
% Display geometry in metres. Tire forces are logged in the yaw frame.
x=r.states(j,:);
cy=cos(x(6)); sy=sin(x(6)); yaw=[cy -sy 0;sy cy 0;0 0 1];
cr=cos(x(4)); sr=sin(x(4)); cp=cos(x(5)); sp=sin(x(5));
orientation=yaw*[cp 0 sp;0 1 0;-sp 0 cp]*[1 0 0;0 cr -sr;0 sr cr];
arms=[p.a p.trackF/2 0;p.a -p.trackF/2 0;-p.b p.trackR/2 0;-p.b -p.trackR/2 0];
pose.cg=x(1:3)+[0 0 p.h];
body=arms*orientation.'+pose.cg;
pose.body=body([1 2 4 3],:);
wheel=arms*yaw.';
wheel(:,1:2)=wheel(:,1:2)+x(1:2);
wheel(:,3)=p.radius+x(13:16).';
pose.contact=wheel-[0 0 p.radius];
force=reshape(r.tires(j,:),4,6); pose.force=force(:,1:3)*yaw.';
heading=x(6)+r.kinematics(j,17:20)+r.suspension(j,9:12);
camber=x(4)+r.suspension(j,5:8);
theta=linspace(0,2*pi,33).';
pose.rims=nan(4*(numel(theta)+1),3);
for i=1:4
    along=[cos(heading(i)),sin(heading(i)),0];
    up=[sin(heading(i))*sin(camber(i)),-cos(heading(i))*sin(camber(i)),cos(camber(i))];
    rows=(i-1)*(numel(theta)+1)+(1:numel(theta));
    pose.rims(rows,:)=wheel(i,:)+p.radius*(cos(theta)*along+sin(theta)*up);
end
end
