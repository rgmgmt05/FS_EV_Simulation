function dx = wheelsReduced(x,tr,s,br,p)
% Four unsprung vertical DOFs and only the two passive front spin DOFs.
mass=[p.muF;p.muF;p.muR;p.muR];
dx=[x(17:20);(tr(:,3)-s(:,1))./mass-p.g;(tr(1:2,4)-br(1:2))/p.wheelJ];
end
