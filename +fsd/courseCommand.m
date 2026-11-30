function [steer,targetSpeed,progress] = courseCommand(pose,priorProgress,route,wheelbase,steerLimit,searchWindow)
% Pure pursuit. Call at a fixed driver sample with progress stored in a Unit Delay.
% pose is [world x, world y, heading, speed]. route is [arc, x, y, target speed].
% Validate the route once before simulation. Each segment has positive length.
progress=priorProgress;
best=inf;
upper=min(route(end,1),priorProgress+searchWindow);
for i=1:size(route,1)-1
    low=route(i,1);
    high=route(i+1,1);
    if high<priorProgress || low>upper
        continue
    end
    origin=route(i,2:3);
    edge=route(i+1,2:3)-origin;
    f=sum((pose(1:2)-origin).*edge)/sum(edge.^2);
    trial=min(upper,max(priorProgress,low+min(1,max(0,f))*(high-low)));
    point=origin+(trial-low)/(high-low)*edge;
    distance=sum((pose(1:2)-point).^2);
    if distance<best
        best=distance;
        progress=trial;
    end
end
preview=min(route(end,1),progress+min(8,max(3,0.5*pose(4))));
goal=interp1(route(:,1),route(:,2:3),preview,'linear');
offset=goal-pose(1:2);
lateral=-sin(pose(3))*offset(1)+cos(pose(3))*offset(2);
if sum(offset.^2)>1e-12
    steer=max(-steerLimit,min(steerLimit,atan(2*wheelbase*lateral/sum(offset.^2))));
else
    steer=0;
end
targetSpeed=interp1(route(:,1),route(:,4),progress,'linear');
end
