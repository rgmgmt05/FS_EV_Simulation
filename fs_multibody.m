function results = fs_multibody()
% Generate native front and rear Simscape Multibody K&C rigs and cross-check travel.
root=fileparts(mfilename('fullpath'));
p=fs_config;
h=readtable(fullfile(root,'config','hardpoints.csv'),'TextType','string');
axles=["Front","Rear"];
results=table;
dynamic=strings(2,1);
for i=1:2
    axle=axles(i);
    [model,travel]=rig(root,h(h.axle==axle,:),p.p,i,axle);
    reference=p.knc(:,(2:4)+4*(i-1));
    errorMax=max(abs(travel(:,2:4)-reference),[],1);
    fprintf('%s native K&C max |error| camber %.4g rad, toe %.4g rad, damper %.4g m\n',axle,errorMax);
    assert(all(errorMax<[3e-5 3e-5 3e-6]),'Native and reduced K&C mismatch on %s.',axle);
    t=array2table(travel,'VariableNames',{'Bump_m','Camber_rad','Toe_rad','DamperTravel_m','Flag'});
    t=addvars(t,repmat(axle,height(t),1),'Before',1,'NewVariableNames','Axle');
    if isempty(results), results=t; else, results=[results;t]; end %#ok<AGROW>
    in=Simulink.SimulationInput(model);
    in=in.setModelParameter('StopTime','0.10','SaveTime','on','TimeSaveName','tout','ReturnWorkspaceOutputs','on');
    out=sim(in);
    assert(isempty(out.ErrorMessage) && abs(out.tout(end)-0.10)<1e-9, ...
        '%s Multibody rig did not finish its dynamic smoke test.',axle);
    dynamic(i)=compose("PASS %s generated rig compiled and ran to %.2f s.",axle,out.tout(end));
end
writetable(results,fullfile(root,'results','multibody-knc.csv'));
writelines(dynamic,fullfile(root,'results','multibody-dynamic.txt'));
end

function [model,travel]=rig(root,h,p,index,axle)
import simscape.multibody.*
model="FS_EV_KNC_"+axle;
file=fullfile(root,'models',model+".slx");
if bdIsLoaded(model)
    current=get_param(model,'FileName');
    assert(isempty(current) || strcmpi(current,file));
    close_system(model,0);
end
xyz=@(key) transpose(h{h.point==key,3:5});
lo=xyz("lower_front"); up=xyz("upper_front"); pivot=xyz("rocker_pivot");
al=lo-xyz("lower_rear"); au=up-xyz("upper_rear");
e=[0;0;1];
mb=Multibody;
addComponent(mb,"World",WorldFrame);
chassis=newBody([0;0;0],p,false);
frame(chassis,"World",[0;0;0],e);
frame(chassis,"LowerPivot",lo,al);
frame(chassis,"UpperPivot",up,au);
frame(chassis,"RockerPivot",pivot,[1;0;0]);
frame(chassis,"Rack",xyz("tierod_inner"),e);
frame(chassis,"SpringAnchor",xyz("shock_fixed"),e);
addComponent(mb,"Chassis",chassis);
connect(mb,"World/W","Chassis/World");

lower=newBody(lo,p,true);
frame(lower,"Pivot",[0;0;0],al);
frame(lower,"Ball",xyz("lower_ball")-lo,e);
frame(lower,"Push",xyz("pushrod_lower")-lo,e);
addComponent(mb,"Lower_Wishbone",lower);
upper=newBody(up,p,true);
frame(upper,"Pivot",[0;0;0],au);
frame(upper,"Ball",xyz("upper_ball")-up,e);
addComponent(mb,"Upper_Wishbone",upper);
hub=xyz("hub");
upright=newBody(hub,p,true);
frame(upright,"LowerBall",xyz("lower_ball")-hub,e);
frame(upright,"UpperBall",xyz("upper_ball")-hub,e);
frame(upright,"Tie",xyz("tierod_outer")-hub,e);
frame(upright,"Hub",[0;0;0],e);
addComponent(mb,"Upright",upright);
rocker=newBody(pivot,p,true);
frame(rocker,"Pivot",[0;0;0],[1;0;0]);
frame(rocker,"Push",xyz("rocker_push")-pivot,e);
frame(rocker,"Damper",xyz("rocker_shock")-pivot,e);
addComponent(mb,"Rocker",rocker);
joint(mb,"Lower_Hinge",RevoluteJoint,"Chassis/LowerPivot","Lower_Wishbone/Pivot");
joint(mb,"Upper_Hinge",RevoluteJoint,"Chassis/UpperPivot","Upper_Wishbone/Pivot");
joint(mb,"Rocker_Hinge",RevoluteJoint,"Chassis/RockerPivot","Rocker/Pivot");
joint(mb,"Lower_Ball",SphericalJoint,"Lower_Wishbone/Ball","Upright/LowerBall");
joint(mb,"Upper_Ball",SphericalJoint,"Upper_Wishbone/Ball","Upright/UpperBall");
rod(mb,"Tie_Rod",xyz("tierod_inner"),xyz("tierod_outer"),"Chassis/Rack","Upright/Tie",p);
rod(mb,"Pushrod",xyz("pushrod_lower"),xyz("rocker_push"),"Lower_Wishbone/Push","Rocker/Push",p);
probe(mb,"HubProbe","Upright/Hub");
probe(mb,"SpringAnchorProbe","Chassis/SpringAnchor");
probe(mb,"DamperProbe","Rocker/Damper");
makeBlockDiagram(mb,simscape.op.OperatingPoint,model);
load_system('sm_lib');
law=model+"/Spring_Damper";
source='sm_lib/Forces and Torques/Spring and Damper Force';
if getSimulinkBlockHandle(source)<0
    choices=find_system('sm_lib','SearchDepth',5,'FollowLinks','on','RegExp','on', ...
        'Name','^Spring\s+and\s+Damper\s+Force$');
    assert(isscalar(choices),'Cannot resolve the Simscape Multibody spring-damper library block.');
    source=choices{1};
end
if index==1, rate=p.springF; damping=p.damperF; else, rate=p.springR; damping=p.damperR; end
natural=norm(xyz("rocker_shock")-xyz("shock_fixed"));
add_block(source,law,'SpringStiffness',num2str(rate,16), ...
    'DampingCoefficient',num2str(damping,16),'NaturalLength',num2str(natural,16));
simscape.addConnection(model+"/SpringAnchorProbe","F",law,"B");
simscape.addConnection(model+"/DamperProbe","F",law,"F");
set_param(model,'Solver','ode15s','StopTime','0.1');
save_system(model,file);

ks=KinematicsSolver(model);
addFrameVariables(ks,"Hub","Translation",model+"/World/W",model+"/HubProbe/F",'LengthUnit','m');
addFrameVariables(ks,"Attitude","Rotation",model+"/World/W",model+"/HubProbe/F",'AngleUnit','rad');
addFrameVariables(ks,"Damper","Translation",model+"/SpringAnchorProbe/F",model+"/DamperProbe/F",'LengthUnit','m');
vars=frameVariables(ks);
id=string(vars.ID);
hubZ=id(contains(id,"Hub.") & endsWith(id,".z",'IgnoreCase',true));
att=id(startsWith(id,"Attitude."));
damper=id(startsWith(id,"Damper."));
assert(isscalar(hubZ) && numel(att)==3 && numel(damper)==3,'Unexpected native frame IDs: %s',strjoin(id,', '));
addTargetVariables(ks,hubZ);
addOutputVariables(ks,[att;damper]);
joints=jointPositionVariables(ks);
guess=string(joints.ID(contains(string(joints.ID),"Rocker_Hinge") | ...
    contains(string(joints.ID),"Lower_Hinge") | contains(string(joints.ID),"Upper_Hinge")));
addInitialGuessVariables(ks,guess);
% Repeat the joint outputs as branch-continuation guesses.
addOutputVariables(ks,guess);
grid=(-0.065:0.0025:0.065).';
travel=[grid,zeros(numel(grid),4)];
middle=find(abs(grid)<1e-10);
for direction=[1 -1]
    initial=zeros(numel(guess),1);
    if direction>0, walk=middle:numel(grid); else, walk=middle:-1:1; end
    for j=walk
        [answer,flag]=solve(ks,hub(3)+grid(j),initial);
        assert(flag==1,'Native solver failed at %g m with flag %d.',grid(j),flag);
        R=cardinal(answer(1),1)*cardinal(answer(2),2)*cardinal(answer(3),3);
        travel(j,2:5)=[-asin(R(3,2)),atan2(R(2,1),R(1,1)),natural-norm(answer(4:6)),flag];
        initial=answer(7:end);
    end
end
end

function result=newBody(~,p,solid)
import simscape.multibody.*
result=RigidBody;
if solid
    geometry=Brick(simscape.Value(p.rigSolidSize*[1 1 1],"m"));
    inertia=UniformDensity(simscape.Value(p.rigSolidDensity,"kg/m^3"));
    body=Solid(geometry,inertia);
    addComponent(result,"Inertia","reference",body);
end
end

function frame(body,name,pos,axis)
import simscape.multibody.*
axis=axis/norm(axis);
from=[0;0;1];
rotAxis=cross(from,axis);
a=atan2(norm(rotAxis),dot(from,axis));
if norm(rotAxis)<1e-13, rotAxis=[1;0;0]; end
rot=ArbitraryAxisRotation(simscape.Value(a,"rad"),rotAxis);
trans=CartesianTranslation(simscape.Value(pos,"m"));
addFrame(body,name,"reference",RigidTransform(rot,trans));
addConnector(body,name);
end

function joint(mb,name,type,left,right)
addComponent(mb,name,type);
connectVia(mb,name,left,right);
end

function rod(mb,name,inboard,outboard,base,fol,p)
import simscape.multibody.*
% Universal plus spherical joints remove passive axial spin with fixed rod length.
% Joint base/follower frames are aligned with the nominal rod axis.
axis=outboard-inboard;
stem=newBody(inboard,p,true);
frame(stem,"In",[0;0;0],axis);
frame(stem,"Out",axis,[0;0;1]);
a=axis/norm(axis);
rot=cross([0;0;1],a);
rotation=ArbitraryAxisRotation(simscape.Value(atan2(norm(rot),a(3)),"rad"),rot);
addComponent(mb,name+"_Axis",RigidTransform(rotation));
connect(mb,base,name+"_Axis/B");
addComponent(mb,name,stem);
joint(mb,name+"_Universal",UniversalJoint,name+"_Axis/F",name+"/In");
joint(mb,name+"_Ball",SphericalJoint,name+"/Out",fol);
end

function probe(mb,name,source)
addComponent(mb,name,simscape.multibody.RigidTransform);
connect(mb,source,name+"/B");
end

function r=cardinal(a,axis)
r=eye(3);
k=mod(axis,3)+1; j=mod(k,3)+1;
r([k j],[k j])=[cos(a) -sin(a);sin(a) cos(a)];
end
