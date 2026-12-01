function [steer,targetSpeed,progress] = courseCommand(pose,priorProgress,route,wheelbase,steerLimit,searchWindow)
% Pure pursuit. Call at a fixed driver sample with progress stored in a Unit Delay.
% pose is [world x, world y, heading, speed]. route is [arc, x, y, target speed].
% Validate the route once before simulation. Each segment has positive length.
progress=priorProgress;
best=inf;
upper=min(route(end,1),priorProgress+searchWindow);
first=max(1,firstAtOrAfter(route,priorProgress)-1);
last=firstAtOrAfter(route,upper);
if route(last,1)>upper, last=last-1; end
for i=first:min(last,size(route,1)-1)
    low=route(i,1);
    high=route(i+1,1);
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
previewValues=routeAt(route,preview);
goal=previewValues(1:2);
offset=goal-pose(1:2);
lateral=-sin(pose(3))*offset(1)+cos(pose(3))*offset(2);
if sum(offset.^2)>1e-12
    steer=max(-steerLimit,min(steerLimit,atan(2*wheelbase*lateral/sum(offset.^2))));
else
    steer=0;
end
current=routeAt(route,progress);
targetSpeed=current(3);
end

function values=routeAt(route,arc)
after=max(2,firstAtOrAfter(route,arc));
before=after-1;
fraction=(arc-route(before,1))/(route(after,1)-route(before,1));
values=route(before,2:4)+fraction*(route(after,2:4)-route(before,2:4));
end

function index=firstAtOrAfter(route,arc)
index=1;
last=size(route,1);
while index<last
    middle=floor((index+last)/2);
    if route(middle,1)<arc
        index=middle+1;
    else
        last=middle;
    end
end
end
