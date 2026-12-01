function checkKinematics(model,c,folder)
% Compare the built, four-corner network to the saved left-corner geometry.
import simscape.multibody.KinematicsSolver
ks=KinematicsSolver(model);
tags=["FL","FR","RL","RR"];
world=model+"/World/W";
cg=model+"/Chassis_Probe/F";
addFrameVariables(ks,"CGPosition","Translation",world,cg,'LengthUnit','m');
addFrameVariables(ks,"CGRotation","Rotation",world,cg,'AngleUnit','rad');
for tag=tags
    hub=model+"/"+tag+"_Hub_Probe/F";
    anchor=model+"/"+tag+"_Spring_Anchor/F";
    rocker=model+"/"+tag+"_Damper_Probe/F";
    addFrameVariables(ks,tag+"Hub","Translation",cg,hub,'LengthUnit','m');
    addFrameVariables(ks,tag+"Attitude","Rotation",cg,hub,'AngleUnit','rad');
    addFrameVariables(ks,tag+"Spring","Translation",anchor,rocker,'LengthUnit','m');
end
vars=frameVariables(ks);
id=string(vars.ID(:));
joints=jointPositionVariables(ks);
jids=string(joints.ID(:));
jointPaths=string(joints.BlockPath(:));
% KinematicsSolver IDs use the joint ordinal. Names are in BlockPath.
rack=jids(endsWith(jointPaths,"/Rack_Prismatic") & endsWith(jids,".p"));
assert(isscalar(rack),'Rack position must be uniquely observable.');
baseIds=[id(startsWith(id,"CGPosition."));id(startsWith(id,"CGRotation."));rack];
assert(numel(baseIds)==7,'Expected six chassis pose targets and one rack target.');
hubZ=strings(4,1);
for i=1:4
    hubZ(i)=id(startsWith(id,tags(i)+"Hub.") & endsWith(id,".z",'IgnoreCase',true));
end
addTargetVariables(ks,[baseIds;hubZ]);
alignIds=strings(0,1);
for tag=tags
    alignIds=[alignIds;id(startsWith(id,tag+"Attitude."));id(startsWith(id,tag+"Spring."))]; %#ok<AGROW>
end
assert(numel(alignIds)==24,'Expected four orientations and four spring vectors.');
guesses=jids(endsWith(jointPaths,"_Hinge") & endsWith(jids,".q"));
assert(numel(guesses)==12,'Expected three suspension hinge guesses for each corner.');
addInitialGuessVariables(ks,guesses);
addOutputVariables(ks,[alignIds;guesses]);
ws=get_param(model,'ModelWorkspace');
l0=evalin(ws,'SpringNominalLengths');
bump=c.knc(:,1);
[~,mid]=min(abs(bump));
series=zeros(4*numel(bump),10);
for i=1:4
    side=1-2*double(mod(i,2)==0);
    col=2+4*double(i>2);
    for direction=[1 -1]
        init=zeros(numel(guesses),1);
        if direction>0, seq=mid:numel(bump); else, seq=mid:-1:1; end
        for k=seq
            target=[0;0;c.p.h;0;0;0;0;repmat(c.p.radius-c.p.h,4,1)];
            target(7+i)=target(7+i)+bump(k);
            [solution,flag]=solve(ks,target,init);
            assert(flag==1,'%s bump %.5g m did not solve (flag %d).',tags(i),bump(k),flag);
            init=solution(25:end);
            j=6*i-5;
            R=rotation(solution(j:j+2));
            fitted=[-asin(max(-1,min(1,R(3,2)))),atan2(R(2,1),R(1,1)),l0(i)-norm(solution(j+3:j+5))];
            reference=c.knc(k,col:col+2).*[side side 1];
            ix=(i-1)*numel(bump)+k;
            series(ix,:)=[bump(k),fitted,reference,fitted-reference];
        end
    end
end
tableOut=array2table(series,'VariableNames',{'Bump_m','Camber_rad','Toe_rad','Stroke_m', ...
    'ReferenceCamber_rad','ReferenceToe_rad','ReferenceStroke_m', ...
    'CamberError_rad','ToeError_rad','StrokeError_m'});
tableOut=addvars(tableOut,repelem(tags(:),numel(bump)),'Before',1,'NewVariableNames','Corner');
writetable(tableOut,fullfile(folder,'native-4-corner-knc.csv'));
assert(all(max(abs(series(:,8:10)),[],1)<[5e-5 5e-5 8e-6]), ...
    'Moving-chassis model disagrees with the original fixture kinematics.');
end

function R=rotation(angles)
R=eye(3);
for i=1:3
    angle=angles(i);
    A=eye(3);
    j=mod(i,3)+1; k=mod(j,3)+1;
    A([j k],[j k])=[cos(angle) -sin(angle);sin(angle) cos(angle)];
    R=R*A;
end
end
