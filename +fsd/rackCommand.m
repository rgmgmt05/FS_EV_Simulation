function travel = rackCommand(d,scale)
% Rack base translation is along chassis +Y.
travel=-scale*d(3);
end
