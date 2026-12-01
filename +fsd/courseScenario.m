function c=courseScenario(c,route,duration)
% Use a standing start facing the first segment in the route frame.
fsd.validateCourse(route);
assert(c.initial(7)==0,'Course runs must use a standing initial state.');
c.initial(1:2)=route(1,2:3);
edge=route(2,2:3)-route(1,2:3);
c.initial(6)=atan2(edge(2),edge(1));
if isnan(duration)
    assert(any(route(:,4)>0),'Set Duration for a route with zero reference speed.');
    duration=ceil(1.25*route(end,1)/mean(route(:,4))+8);
end
assert(isfinite(duration) && duration>0,'Course duration must be positive and finite.');
c.duration=duration;
end
