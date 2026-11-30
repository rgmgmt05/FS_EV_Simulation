function cmd = drivelineCommands(m,tr,br,motorScale,loadScale)
% The load actuators represent the contact patch and brake torques.
cmd=[motorScale*m(1);loadScale*(tr(3:4,4)-br(3:4))];
end
