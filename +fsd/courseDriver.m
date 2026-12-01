function [command,progress]=courseDriver(x,prior,route,p)
% Map the shared path follower to the reduced plant's driver interface.
[steer,speed,progress]=courseCommand(x([1 2 6 7]).',prior,route,p.a+p.b,p.maxSteer,8);
command=[0;0;steer;speed;ones(4,1);zeros(5,1);25];
end
