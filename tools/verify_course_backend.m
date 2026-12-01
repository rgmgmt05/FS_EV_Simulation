function verify_course_backend(backend,routeFile,folder)
% Exercise the production sampled feedback loop on the generated plant.
verify_course_command(fsd.outputFolder(folder));
[r,c]=fs_course_run(routeFile,folder,Backend=backend,Profile="Detailed");
poseError=r.states(1,[1 2 6])-c.initial([1 2 6]).';
poseError(3)=atan2(sin(poseError(3)),cos(poseError(3)));
assert(norm(poseError(1:2))<1e-5 && abs(poseError(3))<1e-5, ...
    'Course start did not match the configured position and heading.');
assert(abs(r.time(end)-c.duration)<0.011,'The course simulation ended before its horizon.');
assert(max(abs(r.environment(:,3)))>0.02 && max(abs(r.environment(:,3)))<=c.p.maxSteer+1e-12, ...
    'Sampled steering feedback was missing or exceeded the steering limit.');
assert(max(abs(r.states(:,12)))>0.03 && max(r.vehicle(:,1))>3, ...
    'The vehicle did not respond to the route commands.');
end
