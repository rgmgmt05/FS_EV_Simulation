function [mb,op] = multibody(model,c,activeCorners)
% One moving six-DOF chassis and four spatial pushrod mechanisms by default.
% An empty model name returns the mechanical network for native assembly.
arguments
    model (1,1) string
    c (1,1) struct
    activeCorners (1,:) string = ["FL","FR","RL","RR"]
end
corners=["FL","FR","RL","RR"];
assert(all(ismember(activeCorners,corners)) && numel(unique(activeCorners))==numel(activeCorners), ...
    'Active corners must be a unique subset of FL, FR, RL and RR.');
active=reshape(find(ismember(corners,activeCorners)),1,[]);
% A chassis-only or rear-only fixture has no front steering mechanism.
% The four-corner Full topology is unchanged when front corners exist.
hasFront=any(active<=2);
emitDiagramPorts=model~="";
import simscape.multibody.*
p=c.p;
mb=Multibody;
mb.Gravity=simscape.Value([0 0 -p.g],"m/s^2");
addComponent(mb,"World",WorldFrame);

chassis=RigidBody;
sprung=p.mass-2*(p.muF+p.muR)-double(hasFront)*c.native.rackMass;
I=MassDistribution(simscape.Value(sprung,"kg"),simscape.Value([0 0 0],"m"), ...
    simscape.Value([p.Ixx p.Iyy p.Izz],"kg*m^2"),simscape.Value([0 p.Ixz 0],"kg*m^2"));
shape=Brick(simscape.Value([p.a+p.b 0.8*p.trackF 0.25],"m"));
addComponent(chassis,"BodyMass","reference",Solid(shape,I));
frame(chassis,"CG",[0;0;0],[0;0;1]);
if hasFront
    frame(chassis,"RackGuide",[0;0;0],[0;1;0]);
    rack=RigidBody;
    addMass(rack,c.native.rackMass,[0;0;0],p.rigSolidSize);
    frame(rack,"Guide",[0;0;0],[0;1;0]);
end
hardpoints=readtable(fullfile(c.root,"config","hardpoints.csv"),'TextType','string');
points=cell(4,1);
for i=active
    tag=corners(i);
    isFront=i<=2;
    if isFront, axle="Front"; along=p.a; else, axle="Rear"; along=-p.b; end
    side=1-2*double(mod(i,2)==0);
    data=hardpoints(hardpoints.axle==axle,:);
    data.x_m=data.x_m+along;
    data.y_m=side*data.y_m;
    data.z_m=data.z_m+p.radius-p.h;
    points{i}=data;
    lo=point(data,"lower_front");
    up=point(data,"upper_front");
    frame(chassis,tag+"_Lower",lo,lo-point(data,"lower_rear"));
    frame(chassis,tag+"_Upper",up,up-point(data,"upper_rear"));
    frame(chassis,tag+"_Rocker",point(data,"rocker_pivot"),[1;0;0]);
    frame(chassis,tag+"_Spring",point(data,"shock_fixed"),[0;0;1]);
    if isFront, carrier=rack; else, carrier=chassis; end
    frame(carrier,tag+"_Tie",point(data,"tierod_inner"),[0;0;1]);
end
addComponent(mb,"Chassis",chassis);
joint(mb,"Chassis_6DOF",SixDofJoint,"World/W","Chassis/CG");
if hasFront
    addComponent(mb,"Steering_Rack",rack);
    joint(mb,"Rack_Prismatic",PrismaticJoint,"Chassis/RackGuide","Steering_Rack/Guide");
end
if emitDiagramPorts
    probe(mb,"Chassis_Probe","Chassis/CG");
end

for i=active
    isFront=i<=2;
    if isFront
        unsprung=p.muF; tieBase="Steering_Rack/";
    else
        unsprung=p.muR; tieBase="Chassis/";
    end
    addCorner(mb,corners(i),points{i},unsprung,p.rigSolidSize,tieBase,c.native,emitDiagramPorts);
end
op=simscape.op.OperatingPoint;
compression=p.mass*p.g/(4*p.tireK);
% Pose is native and all six chassis coordinates evolve freely from t=0.
height=p.h-compression;
op("Chassis_6DOF/Pz/p")=simscape.op.Target(height,"m","high");
op("Chassis_6DOF/Px/v")=simscape.op.Target(0,"m/s","high");
if any(c.initial(1:2)~=0)
    op("Chassis_6DOF/Px/p")=simscape.op.Target(c.initial(1),"m","High");
    op("Chassis_6DOF/Py/p")=simscape.op.Target(c.initial(2),"m","High");
end
if c.initial(6)~=0
    op("Chassis_6DOF/S/angle_axis/ax")=simscape.op.Target(simscape.Value([0 0 1]),"High");
    op("Chassis_6DOF/S/angle_axis/q")=simscape.op.Target(c.initial(6),"rad","High");
end
for tag=corners(active)
    op(tag+"_Lower_Hinge/Rz/q")=simscape.op.Target(0,"rad","low");
    op(tag+"_Upper_Hinge/Rz/q")=simscape.op.Target(0,"rad","low");
    op(tag+"_Rocker_Hinge/Rz/q")=simscape.op.Target(0,"rad","low");
end
if model~=""
    makeBlockDiagram(mb,op,model);
    installWheelStops(model,c,corners,active);
    chassisJoint=model+"/Chassis_6DOF";
    assert(strcmp(get_param(chassisJoint,'PzPositionTargetSpecify'),'on') && ...
        strcmpi(get_param(chassisJoint,'PzPositionTargetPriority'),'High') && ...
        strcmp(get_param(chassisJoint,'PzPositionTargetValueUnits'),'m') && ...
        abs(str2double(get_param(chassisJoint,'PzPositionTargetValue'))-height)<1e-9, ...
        'fsd:MissingChassisHeightTarget','Generated chassis does not preserve the requested vertical position target.');
end
end

function installWheelStops(model,c,corners,active)
% Transform the provisional wheel-rate stops to the lower arm's Rz limits.
% The linearized wheel force at each onset is k_theta * (dq/dz)^2.
z=c.knc(:,1);
travel=[-c.p.droopLimit,c.p.bumpLimit];
assert(travel(1)>=z(1) && travel(1)<0 && travel(2)>0 && travel(2)<=z(end), ...
    'Wheel stop onsets must be within the verified K&C range.');
for i=active
    q=c.kncLowerHinge(:,1+double(i>2));
    assert(all(diff(q)>0),'Left lower arm angle must increase with wheel compression.');
    slope=interp1(z,gradient(q,z),travel);
    bound=interp1(z,q,travel);
    stiffness=c.p.stopRate./slope.^2;
    transition=c.native.stopTransition*slope;
    if mod(i,2)==0
        bound=-fliplr(bound);
        stiffness=fliplr(stiffness);
        transition=fliplr(transition);
    end
    block=model+"/"+corners(i)+"_Lower_Hinge";
    limits=["LowerLimit","UpperLimit"];
    for j=1:2
        name=limits(j);
        set_param(block,name+"Specify",'on', ...
            name+"Bound",num2str(bound(j),16),name+"BoundUnits",'rad', ...
            name+"Stiffness",num2str(stiffness(j),16),name+"StiffnessUnits",'N*m/rad', ...
            name+"Damping",'0',name+"TransitionRegionWidth",num2str(transition(j),16), ...
            name+"TransitionRegionWidthUnits",'rad');
    end
end
end

function addCorner(mb,tag,h,mass,sizeM,tieBase,native,emitDiagramPorts)
import simscape.multibody.*
lo=point(h,"lower_front"); up=point(h,"upper_front");
al=lo-point(h,"lower_rear"); au=up-point(h,"upper_rear");
lb=point(h,"lower_ball"); ub=point(h,"upper_ball");
p=point(h,"rocker_pivot"); h0=point(h,"hub");
lpush=point(h,"pushrod_lower"); rpush=point(h,"rocker_push");
e=[0;0;1];
lower=RigidBody;
addMass(lower,native.lowerMassFraction*mass,mean([lo point(h,"lower_rear") lb],2)-lo,sizeM);
frame(lower,"Pivot",zeros(3,1),al); frame(lower,"Ball",lb-lo,e); frame(lower,"Push",lpush-lo,e);
addComponent(mb,tag+"_Lower_Wishbone",lower);
upper=RigidBody;
addMass(upper,native.upperMassFraction*mass,mean([up point(h,"upper_rear") ub],2)-up,sizeM);
frame(upper,"Pivot",zeros(3,1),au); frame(upper,"Ball",ub-up,e);
addComponent(mb,tag+"_Upper_Wishbone",upper);
upright=RigidBody;
uprightFraction=1-native.lowerMassFraction-native.upperMassFraction-native.rockerMassFraction-2*native.rodMassFraction;
addMass(upright,uprightFraction*mass,zeros(3,1),sizeM);
frame(upright,"LowerBall",lb-h0,e); frame(upright,"UpperBall",ub-h0,e);
frame(upright,"Tie",point(h,"tierod_outer")-h0,e); frame(upright,"Hub",zeros(3,1),e);
addComponent(mb,tag+"_Upright",upright);
rocker=RigidBody;
damper=point(h,"rocker_shock");
addMass(rocker,native.rockerMassFraction*mass,mean([p,rpush,damper],2)-p,sizeM);
frame(rocker,"Pivot",zeros(3,1),[1;0;0]);
frame(rocker,"Push",rpush-p,e); frame(rocker,"Damper",damper-p,e);
addComponent(mb,tag+"_Rocker",rocker);
joint(mb,tag+"_Lower_Hinge",RevoluteJoint,"Chassis/"+tag+"_Lower",tag+"_Lower_Wishbone/Pivot");
joint(mb,tag+"_Upper_Hinge",RevoluteJoint,"Chassis/"+tag+"_Upper",tag+"_Upper_Wishbone/Pivot");
joint(mb,tag+"_Rocker_Hinge",RevoluteJoint,"Chassis/"+tag+"_Rocker",tag+"_Rocker/Pivot");
joint(mb,tag+"_Lower_Ball",SphericalJoint,tag+"_Lower_Wishbone/Ball",tag+"_Upright/LowerBall");
joint(mb,tag+"_Upper_Ball",SphericalJoint,tag+"_Upper_Wishbone/Ball",tag+"_Upright/UpperBall");
rod(mb,tag+"_Tie_Rod",point(h,"tierod_inner"),point(h,"tierod_outer"), ...
    tieBase+tag+"_Tie",tag+"_Upright/Tie",native.rodMassFraction*mass,sizeM);
rod(mb,tag+"_Pushrod",lpush,rpush,tag+"_Lower_Wishbone/Push",tag+"_Rocker/Push", ...
    native.rodMassFraction*mass,sizeM);
if emitDiagramPorts
    % Full connects these ports when it adds force and measurement blocks.
    probe(mb,tag+"_Hub_Probe",tag+"_Upright/Hub");
    probe(mb,tag+"_Spring_Anchor","Chassis/"+tag+"_Spring");
    probe(mb,tag+"_Damper_Probe",tag+"_Rocker/Damper");
end
end

function addMass(body,mass,center,sizeM)
import simscape.multibody.*
shape=Brick(simscape.Value(sizeM*[1 1 1],"m"));
moment=mass*sizeM^2/6;
inertia=MassDistribution(simscape.Value(mass,"kg"),simscape.Value(center,"m"), ...
    simscape.Value(moment*[1 1 1],"kg*m^2"));
addComponent(body,"Mass","reference",Solid(shape,inertia));
end

function x=point(table,name)
x=table{table.point==name,3:5}.';
end

function frame(body,name,pos,axis)
import simscape.multibody.*
addFrame(body,name,"reference",RigidTransform(rotation(axis),CartesianTranslation(simscape.Value(pos,"m"))));
addConnector(body,name);
end

function r=rotation(axis)
import simscape.multibody.*
axis=axis/norm(axis);
ez=[0;0;1];
a=cross(ez,axis);
angle=atan2(norm(a),dot(ez,axis));
if norm(a)<1e-13, a=[1;0;0]; end
r=ArbitraryAxisRotation(simscape.Value(angle,"rad"),a);
end

function joint(mb,name,component,base,follower)
addComponent(mb,name,component);
connectVia(mb,name,base,follower);
end

function rod(mb,name,inboard,outboard,base,follower,mass,sizeM)
import simscape.multibody.*
axis=outboard-inboard;
link=RigidBody;
addMass(link,mass,axis/2,sizeM);
frame(link,"In",zeros(3,1),axis); frame(link,"Out",axis,[0;0;1]);
addComponent(mb,name+"_Axis",RigidTransform(rotation(axis)));
connect(mb,base,name+"_Axis/B");
addComponent(mb,name,link);
joint(mb,name+"_Universal",UniversalJoint,name+"_Axis/F",name+"/In");
joint(mb,name+"_Ball",SphericalJoint,name+"/Out",follower);
end

function probe(mb,name,source)
addComponent(mb,name,simscape.multibody.RigidTransform);
connect(mb,source,name+"/B");
end
