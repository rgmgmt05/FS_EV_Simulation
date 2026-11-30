function [dx,drive] = wheels(x,tr,s,br,shaft,p)
mu=[p.muF;p.muF;p.muR;p.muR];
drive=[0;0;shaft(:)];
dx=[x(17:20);(tr(:,3)-s(:,1))./mu-p.g;(drive+tr(:,4)-br)/p.wheelJ];
end
