function pose=nativeReplayPose(r,p,j)
% Draw the measured native chassis and hub frames at the logged time.
chassis=r.chassisMotion(j,:);
pose.cg=chassis(1:3);
orientation=reshape(chassis(7:15),3,3);
arms=[p.a p.trackF/2 0;p.a -p.trackF/2 0;-p.b -p.trackR/2 0;-p.b p.trackR/2 0];
pose.body=arms*orientation.'+pose.cg;
frames=reshape(r.hubMotion(j,:),18,4);
wrenches=reshape(r.nativeWrench(j,:),6,4);
pose.force=wrenches(1:3,:).';
pose.contact=zeros(4,3);
theta=linspace(0,2*pi,33).';
pose.rims=nan(4*(numel(theta)+1),3);
for i=1:4
    center=frames(1:3,i).';
    axle=frames(10:12,i);
    radial=[0;0;1]-axle*axle(3);
    radial=radial/max(norm(radial),eps);
    forward=cross(axle,radial);
    pose.contact(i,:)=center-p.radius*radial.';
    rows=(i-1)*(numel(theta)+1)+(1:numel(theta));
    pose.rims(rows,:)=center+p.radius*(cos(theta)*forward.'+sin(theta)*radial.');
end
end
