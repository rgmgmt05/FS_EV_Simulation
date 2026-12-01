function verify_course_backend(backend,routeFile,folder)
% Exercise the production sampled feedback loop on the generated plant.
folder=fsd.outputFolder(folder);
verify_course_command(folder);
held=fsd.alignCourseCommand([0;0.02;0.02;0.04],[1;2;3;4],[0;0.019;0.02;0.039;0.04;0.05]);
assert(isequal(held,[1;1;3;3;4;4]),'Course logging must preserve the held command at every timestamp.');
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
solver="ode4";
step=c.step;
sensorDelay=0;
replayFile=fullfile(folder,"replay.mat");
replayRows=numel(r.time);
if backend=="Full"
    solver="ode15s";
    step=c.native.mainMaxStep;
    sensorDelay=0.02;
    saved=load(replayFile,'r');
    [found,rows]=ismember(saved.r.time,r.time);
    replayRows=numel(rows);
    assert(all(found) && rows(1)==1 && rows(end)==numel(r.time) && ...
        replayRows<=ceil(r.time(end)/0.01)+1,'Unexpected sample times in the Full replay.');
    assert(isequal(saved.r.nativeWrench,r.nativeWrench(rows,:)) && ...
        isequal(saved.r.hubMotion,r.hubMotion(rows,:)) && ...
        isequal(saved.r.chassisMotion,r.chassisMotion(rows,:)), ...
        'The Full view must keep the original native motion and forces at the sampled times.');
end
replayInfo=dir(replayFile);
runtime=struct('revision',getenv('GITHUB_SHA'),'matlab',version,'products',{ver}, ...
    'backend',backend,'solver',solver,'step_limit_s',step,'driver_sample_s',0.02, ...
    'driver_sensor_delay_s',sensorDelay,'duration_s',r.time(end),'trace_rows',numel(r.time), ...
    'replay_rows',replayRows,'replay_bytes',replayInfo.bytes);
writelines(jsonencode(runtime,PrettyPrint=true),fullfile(folder,"runtime.json"));
end
