function check = fs_verify(kind,r,c)
% Structural, exact low-level balances and integrated acceptance criteria.
switch kind
    case "structure"
        structural(c);
    case "mechanisms"
        mechanisms(c);
    case "signals"
        signals(r,c);
    case "maneuver"
        maneuver(r,c);
    otherwise
        error('Unknown check group %s.',kind);
end
check=true;
end

function structural(c)
m='FS_EV';
names={'Driver_Environment','Corner_Kinematics_Steering','Double_Wishbone_Pushrod', ...
    'Four_Tire_Contacts','Aerodynamics','Single_Motor_Inverter','Reduction_Gear', ...
    'Chain_Sprockets','Mechanical_LSD','Left_Right_Halfshafts','Four_Wheel_Inertias', ...
    'Four_Wheel_Brakes','Sprung_Body_6DOF','Battery_SOC_and_Thermal','Vehicle_Control'};
for i=1:numel(names)
    ports=get_param([m '/' names{i}],'PortHandles');
    for handle=[ports.Inport ports.Outport]
        assert(get_param(handle,'Line')>0,'Open port at %s.',names{i});
    end
end
motor=find_system(m,'SearchDepth',1,'RegExp','on','Name','Motor_Inverter$');
assert(numel(motor)==1,'Expected one traction motor.');
links={ 'Reduction_Gear',1,'Single_Motor_Inverter';'Chain_Sprockets',1,'Reduction_Gear'; ...
    'Mechanical_LSD',2,'Chain_Sprockets';'Mechanical_LSD',4,'Left_Right_Halfshafts'; ...
    'Four_Wheel_Inertias',5,'Left_Right_Halfshafts'};
for i=1:size(links,1)
    ports=get_param([m '/' links{i,1}],'PortHandles');
    line=get_param(ports.Inport(links{i,2}),'Line');
    source=get_param(line,'SrcBlockHandle');
    assert(strcmp(get_param(source,'Name'),links{i,3}),'Wrong powertrain path.');
end
h=readtable(fullfile(c.root,'config','hardpoints.csv'),'TextType','string');
assert(height(h)==28 && numel(unique(h.point))==14 && numel(unique(h.axle))==2, ...
    'Both independent double-wishbone/pushrod geometries are required.');
end

function mechanisms(c)
previous=path;
cleanup=onCleanup(@() path(previous)); %#ok<NASGU>
addpath(fullfile(c.root,'kernels'));
p=c.p; x=c.initial; x(31:32)=[105;95]; x(23:24)=[99;98];
kin=rotational_kinematics(x,p);
assert(abs(kin(1)/(p.gearRatio*p.chainRatio)-mean(x(31:32)))<1e-11);
for command=[30 -30]
    m=[command;kin(1)];
    g=gear(m,kin,p); ch=chain(g,kin,p);
    assert(g(2)>=0 && ch(2)>=0);
    assert(abs(command*kin(1)-g(2)-ch(2)-ch(1)*kin(3))<1e-10);
    if command>0
        assert(abs(ch(1)/command-p.gearRatio*p.chainRatio*p.gearEta*p.chainEta)<1e-12);
    else
        assert(abs(ch(1)/command-p.gearRatio*p.chainRatio/(p.gearEta*p.chainEta))<1e-12);
    end
    for choice=1:3
        cfg=c.variant; cfg(1)=choice;
        shaft=[55;65];
        [dx,z]=differential(x,ch,kin,shaft,cfg,p);
        assert(z(4)>0 && z(5)>0 && abs(sum(z(6:7))-ch(1))<1e-10);
        symmetric=x; symmetric(31:32)=mean(x(31:32));
        [~,zero]=differential(symmetric,ch,kin,shaft,cfg,p);
        assert(abs(zero(4))<1e-12);
        J=p.sideJ*eye(2)+0.25*(p.motorJ*(p.gearRatio*p.chainRatio)^2+p.diffJ)*ones(2);
        assert(abs(x(31:32).'*J*dx(1:2)+shaft.'*x(31:32)+z(5)-ch(1)*kin(3))<1e-8);
    end
end
K=c.knc;
assert(all(c.kncQuality(:,1)<1e-8) && all(c.kncQuality(:,2)>0.05));
assert(all(abs(K(1,[2 3 6 7])-K(end,[2 3 6 7]))>1e-4));
assert(all(K(1,[4 8])<0) && all(K(end,[4 8])>0));
assert(all(K(:,[5 9])>0.05,'all'));
standing=zeros(4,5);
for choice=1:2
    cfg=c.variant; cfg(4)=choice;
    corners=suspension(standing,cfg,p,K);
    target=(p.mass-2*(p.muF+p.muR))*p.g;
    assert(abs(sum(corners(:,1))-target)<1e-8);
    standing(:,3)=[0.02;-0.02;0.02;-0.02];
    loaded=suspension(standing,cfg,p,K);
    assert(all(loaded([1 3],1)>corners([1 3],1)) && all(loaded([2 4],1)<corners([2 4],1)));
    assert(nnz(abs(loaded(:,3))>1e-4)==4,'Bump steer response was missing.');
    standing(:)=0;
end
end

function signals(r,c)
fields=fieldnames(r);
for i=1:numel(fields)
    assert(all(isfinite(r.(fields{i})),'all'),'NaN or Inf in %s.',fields{i});
end
assert(abs(r.time(end)-c.duration)<0.02,'Simulation duration mismatch.');
x=r.states; p=c.p;
assert(all(abs(x(:,4:5))<0.65,'all') && all(r.vehicle(:,1)<95),'Unexpected high speed or body tilt.');
assert(all(r.tires(:,9:12)>=0,'all') && all(abs(r.tires(:,17:20))<=2,'all'));
assert(max(abs(r.driveTorques(:,1:2)),[],'all')<1e-12,'Front axle has drive torque.');
assert(max(abs(r.shaftKinematics(:,3)-mean(r.differential(:,1:2),2)))<1e-8);
assert(min(r.gear(:,2))>-1e-8 && min(r.chain(:,2))>-1e-8 && min(r.differential(:,5))>-1e-8);
assert(max(abs(r.motor(:,3)-r.gear(:,2)-r.chain(:,2)-r.chain(:,1).*r.shaftKinematics(:,3)))<1e-7);
b=r.battery;
assert(all(b(:,1)>p.socMin & b(:,1)<p.socMax) && all(b(:,2)>=p.packVmin-1e-8 & b(:,2)<=p.packVmax+1e-8));
assert(max(abs(b(:,11)-b(:,4)))<1e-6,'DC load and terminal power differ.');
assert(max(abs(b(:,9)-b(:,4)-b(:,5)-b(:,10)))<1e-6,'Pack chemical energy balance differs.');
assert(max(abs(r.motor(:,4)-r.motor(:,3)-r.motor(:,5)-r.motor(:,6)-p.auxW))<1e-6);
end

function maneuver(r,c)
v=r.vehicle(:,1); x=r.states; t=r.time; ax=r.vehicle(:,2); yaw=r.vehicle(:,5);
switch c.scenario
    case "Acceleration"
        yawMax=max(abs(yaw));
        diffMax=max(abs(r.differential(:,3)));
        assert(v(end)>18 && max(ax)>3 && yawMax<0.04 && x(end,25)<x(1,25) && diffMax<0.25, ...
            'Acceleration: speed %.3f m/s; peak ax %.3f m/s^2; yaw %.5f rad/s; differential %.5f rad/s.', ...
            v(end),max(ax),yawMax,diffMax);
    case "Braking"
        assert(v(1)>17 && v(end)<1 && min(ax)<-4 && min(r.battery(:,4))<-500);
    case "StepSteer"
        assert(mean(yaw(t>4))>0.35 && mean(r.vehicle(t>4,3))>3);
    case "Circle"
        last=t>t(end)-3;
        radius=mean(v(last))/mean(yaw(last));
        assert(radius>5 && radius<20 && std(yaw(last))<0.12);
    case "Skidpad"
        assert(mean(yaw(t>4 & t<9))>0.45 && mean(yaw(t>15 & t<20))<-0.45);
    case "Endurance"
        rmse=sqrt(mean((v(t>4)-r.environment(t>4,4)).^2));
        assert(rmse<3 && x(end,25)<x(1,25));
    case "SplitMu"
        assert(max(abs(r.differential(:,3)))>0.1 && max(r.differential(:,5))>0.1);
    case "Bump"
        assert(max(abs(r.kinematics(:,9:12)),[],'all')>0.005 && max(abs(x(:,4)))>0.003);
end
end
