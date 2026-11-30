function verify_course_command(folder)
% Algebraic fixture before connecting the controller to the full plant.
route=[0 0 0 5;10 10 0 5;20 20 0 0];
[left,target,along]=fsd.courseCommand([2 1 0 4],0,route,1.6,0.45,8);
[right,~,~]=fsd.courseCommand([2 -1 0 4],0,route,1.6,0.45,8);
assert(left<0 && abs(left+right)<1e-12,'Mirrored tracking commands must oppose.');
assert(abs(along-2)<1e-12 && abs(target-5)<1e-12,'Incorrect route projection or reference speed.');
[~,endSpeed,finish]=fsd.courseCommand([20 0 0 0],19,route,1.6,0.45,8);
assert(endSpeed==0 && finish==20,'Route end must request zero speed.');
crossing=[0 0 0 4;5 5 0 4;10 5 5 4;15 0 5 4;20 0 0 4;25 -5 0 0];
[~,~,branch]=fsd.courseCommand([0 0 0 4],0,crossing,1.6,0.45,8);
assert(branch==0,'The route cursor jumped at a self-crossing.');
[limited,~,~]=fsd.courseCommand([2 1 pi/2 1],0,route,1.6,0.03,8);
assert(abs(limited)<=0.03,'Steering limit was exceeded.');
writelines(["PASS signed mirrored steering";"PASS projected speed and progress"; ...
    "PASS finish reference";"PASS self-crossing cursor";"PASS steering clamp"], ...
    fullfile(folder,'course-controller-tests.txt'));
end
