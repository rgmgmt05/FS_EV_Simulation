function [command,progress]=fullCourseDriver(x,prior,route,p)
% Full has four additional road-height rate commands.
[reduced,progress]=courseDriver(x,prior,route,p);
command=[reduced;zeros(4,1)];
end
