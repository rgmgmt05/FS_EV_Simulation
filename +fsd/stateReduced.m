function x = stateReduced(z,w)
% Only these 28 rates are integrated in Simulink; the other six are observations.
x=[z(1:22);w(6:7);z(23:28);w(4:5);w(8:9)];
end
