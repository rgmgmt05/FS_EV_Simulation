function xy=planarWheelCenters(x,p)
% World XY centers in FL, FR, RL, RR order for the reduced model.
axle=[p.a p.a -p.b -p.b];
side=0.5*[p.trackF -p.trackF p.trackR -p.trackR];
heading=x(:,6);
xy=zeros(size(x,1),8);
xy(:,1:2:end)=x(:,1)+cos(heading).*axle-sin(heading).*side;
xy(:,2:2:end)=x(:,2)+sin(heading).*axle+cos(heading).*side;
end
